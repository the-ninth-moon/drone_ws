# YOPO 接入实机

YOPO 是策略网络 + 局部轨迹规划器。实机侧复用仿真的同一套桥接，深度改用 D435i。
**默认运行方式：GPS 定位 + YOPO 规划，VINS 不启动。**

## 数据流

```text
D435i depth (480x270, 16UC1 毫米, 30 fps)
        │  yopo_px4_bridge: ×0.001 → 米，再按 88.7°→90° 重映射到 160x96
        ▼
/depth_image ──► YOPO 策略节点（~/YOPO，源码不改）
/sim/odom  ◄──── yopo_px4_bridge ◄── /drone/telemetry/odometry
/move_base_simple/goal  ◄── 网页地图点击 / V1 goto / send_goal.sh
        │
        └──► /so3_control/pos_cmd (quadrotor_msgs/PositionCommand)
                    │  v_world = v_ref + kp·(p_ref − p_now)
                    │  v_body  = R(−yaw)·v_world
                    ▼
             /drone/cmd_vel ──► drone_px4_node ──► PX4 offboard
```

## 清除目标点（网页按钮）

页面的「✕ 清除目标点」调用桥接自己的 `std_srvs/Trigger` 服务
`/yopo_px4_bridge/clear_goal`：

- 立刻把速度归零并保持位置，**YOPO 栈继续运行**（相机、策略网、桥接都不停）；
- 内部把目标点闸门关掉（`_goal_seen=false`），并清 `_had_reference`，避免"没有目标"
  被误判成断流而触发 5 s 自动降落；
- 再点一次地图发目标，YOPO 立刻恢复输出。

命令行等价：

```bash
ros2 service call /yopo_px4_bridge/clear_goal std_srvs/srv/Trigger "{}"
```

## 组件

| 位置 | 作用 |
|---|---|
| `run_yopo_hardware.sh`（本仓库） | 用实机域（`ROS_DOMAIN_ID=0`）调用 overlay 的硬件启动器 |
| `~/yopo_px4_ws/scripts/start_yopo_hardware.sh` | 相机 → 桥接 → 策略节点；复用已在跑的相机 |
| `~/yopo_px4_ws/scripts/yopo_hardware_main.py` | 硬件 settings（`env='simulation'`、`visualize=False`），**不改 YOPO 源码** |
| `~/yopo_px4_ws/src/.../bridge_node.py` | 深度单位换算、FOV 重映射、`PositionCommand → /drone/cmd_vel`、安全兜底 |
| `drone_manager/systemd/drone-yopo.service` | user unit，`Restart=on-failure`，**可设为开机自启** |
| `drone_manager/config/tasks.json` | 任务 `yopo_hardware`（`autostart_allowed: true`） |
| `tools/drone_web/yopo_*.py` | 网页面板：状态、启停/重启、目标点 |
| `tools/yopo_tune.py` | 单次飞行用例 + 指标（速度、抖动、跟踪误差、路径比），调参用 |

## 部署与运行

YOPO 现在是**常开**的：没有目标点就完全不输出，所以可以开机就起、起飞前就起。

```bash
# 1. 安装/刷新 unit
cd ~/drone_ws && ./drone_manager/scripts/install

# 2. 设为开机自启（可选；也可以用管理页的开关）
./drone_manager/scripts/drone-manager autostart on yopo_hardware

# 3. 启动（随时，不需要先起飞）
./drone_manager/scripts/drone-manager start yopo_hardware

# 4. 起飞、用方向键飞都行；点地图/发目标的那一刻 YOPO 才接管
~/yopo_px4_ws/scripts/send_goal.sh 5 0 2
```

## 安全门：没有目标点就完全不说话

YOPO 一拿到 odom + 深度就会开始跟踪它配置里的默认目标（`[50,0,2]`）。实机启动器
给桥接加了 `require_goal:=true`，语义是**完全沉默**：

> **收到 `/move_base_simple/goal` 之前，桥接一个字节都不发**（不是发零速度！）。
> 因此整条栈可以从开机就跑，起飞、摇杆、网页方向键都完全正常。

为什么不能发零速度：`/drone/cmd_vel` 上有多个源（网页方向键、YOPO），桥接一旦
50 Hz 发零，摇杆的命令会被立刻覆盖，飞机就"按不动"了（2026-11-05 实机复现）。
沉默之后由飞控节点自己的 0.3 s 命令超时保证悬停。

收到目标后桥接会：

1. 立刻接管 offboard（`/drone/control/offboard`）——否则飞机在 POSCTL 里根本
   不执行速度设定；
2. 开始按 40–50 Hz 输出 `cmd_vel`，并在 `/yopo_px4_bridge/following` 上发布
   `true`（网页据此显示"YOPO 正在飞"）；
3. 只有在 `POSCTL/ALTCTL/HOLD/STABILIZED/MANUAL/ACRO/CIRCLE` 这些"人在飞"的模式
   下才接管；`LAND/RTL/TAKEOFF/AUTO.*/FAILSAFE` 一律不碰——否则降落到一半会被
   桥接重新拽回 offboard（SITL 实测：land 被接受但飞机一直悬停不落地）。

`clear_goal` 之后桥接重新沉默，摇杆立即恢复控制。

桥接还自带：参考/里程计/深度断流 → 立即零速，5 s 后调用 `/drone/control/land`
（仅在确认离地、且确实由 YOPO 飞过时）。

## 目标点监督：为什么以前"到不了第二个点"

`test_yopo_ros.py` 里到达判据是 **5 m**：

```python
if np.linalg.norm(pos - self.goal) < 5 and not self.arrive:
```

两个后果都实测到了：

1. **每个目标点都会在 5 m 外停住**，看起来"没朝目标飞"；
2. 停住之后再点一个 **5 m 以内**的新目标，下一帧 odom 就满足判据，YOPO 直接
   打印 `Arrive!` 并且再也不动——这就是"第二个目标点无法到达"。

处理方式（YOPO 源码不动）：

- `yopo_hardware_main.py` 在导入后替换 `YopoNet.callback_odometry`，把到达半径
  改成 `YOPO_ARRIVE_RADIUS_M`（默认 **0.6 m**）；
- 桥接做目标点监督：距目标 **2.0 m** 内判定到达，输出零速度并沉默（`goal reached`）；
- 最后 **4 m** 把速度上限收到 **0.5 m/s**（`approach_radius_m` / `approach_speed_m_s`），
  否则 2 m/s 掠过目标点时最近只能到 2 m 左右。

> 没有监督时，YOPO 飞过目标点后仍在朝"身后的目标"规划，会**绕着目标点转圈**
> （SITL 实测：9 m 的目标飞了 30 m 路径，最后仍在 8 m 外）。这是局部策略的
> 固有性质，不是 bug。

### 目标高度锚定到"当前高度"

YOPO 的 `callback_set_goal` 把目标高度写死成 `2.0`（绝对，里程计系）。实机的 EKF 局地原点
不一定在地面——**室内开机实测 `z = -32.7 m`**，这时点任何目标都等于让它"爬升 35 m"。

`yopo_hardware_main.py` 里已把目标高度改成**点击时的高度**（`self.odom` 的 z），
效果就是水平飞、不额外升降。实机出外场仍建议整机断电重启一次，让 EKF 用 GPS 重新定高。

### 绕圈（局部极小）与"无进展"保护

实飞出现过：给了目标点，飞机却以约 2 m/s 绕着它转圈。PX4 日志还原出来的规律很整齐：

| 观测量 | 值 |
|---|---|
| 圆拟合圆心 | (11, −3.5)，与目标点 (12.3, −3.0) 基本重合 |
| 半径 | ≈ 19.7 m |
| 速度 | 2.0 m/s（顶在桥接限幅上） |
| 航向角速度 | ≈ 6°/s |
| `r = v / ω` | 2.0 / 0.105 ≈ **19 m**，与实测一致 |

也就是说它在做**稳定切向飞行**：机头（yaw）跟着目标转，速度却一直与目标方位差 ~90°，两者构成一个
极限环。半径完全由速度和转速决定。

同时高度从 2 m 爬到 5 m——那一片障碍箱高 3 m（y 在 ±1.4、x 在 8/12/16/20/24 一线上），
说明策略确实在避让。

已排除的接线级原因：

- 四元数 NED→ENU/FLU 转换：数值验证（NED 单位四元数 → yaw 90°，NED yaw 90° → yaw 0°）正确；
- 机体横向轴符号：直接发 `+y`（左移）实测位移方向偏差 −4°，正确；
- 目标切换的旧轨迹残留：已在本节上文修掉，与此无关。

结论：这是**局部策略的局部极小**——目标点离障碍箱只有 1 m，它既不敢贴近，也看不到绕过去的路，
就在箱边绕圈。策略只有 5 m 视野、没有记忆，靠调参解决不了。

因此桥接加了「无进展」保护：

| 参数 | 默认 | 含义 |
|---|---|---|
| `no_progress_timeout_s` | 25 s | 跟了这么久仍然没有接近 |
| `no_progress_tolerance_m` | 1.0 m | “接近”的判据（比历史最近距离再近 1 m） |

触发后桥接输出零速、静默，并打印：

```
no progress for 25 s (closest 7.04 m): holding, YOPO is probably stuck
behind an obstacle - click a different goal
```

它把「无限绕圈」变成「停住 + 明确的提示」，操作员换一个点即可。两个参数设为 0 可关闭。

> 应急经验：目标点不要贴着障碍物点（留 2 m 以上），也不要隔着障碍点目标；仿真里那片
> 3 m 高的箱子在 2 m 飞行高度上完全挡住视线，只能绕行。

### 直接点新目标 vs 先清除再点

实飞发现：**第一个目标还没结束时直接点第二个点，动作明显差于"先清目标再点"**。
原因是两处状态残留（已修）：

1. **YOPO 侧**：`callback_set_goal()` 只改 `self.goal`，`ctrl_time` 和上一条轨迹的
   `optimal_poly_*` 仍指向旧目标，控制 tick 会继续把**旧轨迹的尾巴**按 50 Hz 发出去，
   直到下一帧深度图才替换——这段时间桥接把它当真，动作就是"往老方向走"。
   清除目标之所以"看起来正常"，只是因为桥接停止转发深度，把同一份状态冻住了。
   → 现在 `yopo_hardware_main.py` 替换 `callback_set_goal`：`ctrl_time=None`、
   `desire_init=False`，**在下一帧深度图重算轨迹之前不发任何东西**。
2. **桥接侧**：`_on_goal` 之前会立刻用"当前这条 PositionCommand"发一帧，而那可能正是
   旧目标轨迹的尾部或 EMPTY 到达标记。→ 现在改成丢弃 `_cmd`、复位整形滤波器，
   等 YOPO 下一帧 READY 再开始输出（实测中断约 45 ms）。

对照工具：[tools/yopo_retarget_check.py](yopo_retarget_check.py) —— 连续两段：
先飞一个目标，再垂直方向给新目标，分别测"直接点"和"清除后再点"的前 3 s 方向偏差
与 10 s 位移。

## 控制方式与限速

**YOPO 不发姿态角。** 它输出的是 `quadrotor_msgs/PositionCommand`，字段只有：

```
position / velocity / acceleration / yaw / yaw_dot / kx / kv / trajectory_flag
```

没有任何姿态角或角速度字段。控制链是**位置/速度跟踪**：

```
YOPO PositionCommand
   │  yopo_px4_bridge:
   │    v_world  = v_ref + kp·(p_ref − p_now)      # 前馈 + 位置反馈
   │    限幅(接近目标时收到 approach_speed)
   │    整形：一阶低通 command_smoothing_s + 加速度上限 max_accel
   │    v_body   = R(−yaw)·v_world                 # 转到机体系
   │    yaw_rate = yaw_dot + kyaw·Δyaw             # 航向角速度
   ▼
/drone/cmd_vel (TwistStamped, base_link)
   │  drone_px4_node: MAVSDK Offboard set_velocity_body(VelocityBodyYawspeed)
   ▼
PX4 内部姿态/角速度控制器 → 电机
```

也就是说 PX4 自己闭环姿态，机载侧只给「机体速度 + 航向角速度」，没有直接把姿态角
塞进飞控。

### 限速（四层）

| 层 | 位置 | 参数 | 值 |
|---|---|---|---|
| **规划** | `~/YOPO/YOPO/config/traj_opt.yaml` | `velocity` | **3.0**（`YOPO_MAX_VEL` 覆盖） |
| 桥接 | `yopo_px4_bridge` | `max_speed_m_s` | **2.0**（矢量模，`YOPO_MAX_SPEED` 覆盖） |
| 桥接（末端） | `yopo_px4_bridge` | `approach_speed_m_s` | 最后 4 m 收到 **0.5** |
| 飞控节点 | `hardware.yaml` | `max_speed_m_s` | 5.0（每轴 + 矢量模，所有客户端的公共上限） |
| 桥接 | `yopo_px4_bridge` | `max_yaw_rate_rad_s` | **0.8**（`YOPO_MAX_YAW_RATE`） |
| 飞控节点 | `hardware.yaml` | `max_yaw_rate_rad_s` | 1.5（手动飞行用，与 SITL 一致） |

`max_accel_m_s2`（默认 **2.0**）和 `command_smoothing_s`（默认 **0.15 s**）不是限速，
是**整形**：这是"一卡一卡"的根因修复，见下面的仿真调参一节。

**YOPO 自己的速度配置是 `traj_opt.yaml` 里的 `velocity`**（注释写明 "velocity in
testing (modifiable)"）。`policy/primitive.py` 的换算关系：

```python
ratio        = velocity / vel_max_train        # 测试时
vel_max      = ratio * vel_max_train           # = velocity
acc_max      = ratio² * acc_max_train          # 速度降 N 倍，加速度降 N² 倍
segment_time = sgm_time / ratio                # 轨迹在时间上被拉长
```

它不是一个纯粹的「速度上限」，而是**整体时间尺度缩放**（速度、加速度、时长一起变）：

| `velocity` | `vel_max` | `acc_max` | 单段时长 | SITL 实测（9 m 目标） |
|---|---|---|---|---|
| 6.0（训练值） | 6.0 | 6.0 | 1.67 s | 1.2 m/s，但绕圈，30 m 路径只前进 9 m |
| **3.0（当前）** | **3.0** | **1.5** | **3.3 s** | **0.7–1.0 m/s，路径比 1.09，抖动 0.02–0.21/s** |
| 2.0 | 2.0 | 0.67 | 5.0 s | 0.3 m/s，加速度太小，几乎"爬" |
| 1.0 | 1.0 | **0.17** | 10.0 s | 极慢，实测参考速度只有 0.005 m/s |

另外 `endstate_vp = pred * vel_max`（`policy/state_transform.py`），所以网络预测的
速度也按这个比例缩放——**降 velocity 就是降"想飞多快"**，不只是限幅。

> `vel_max_train` / `acc_max_train` 是网络训练时的归一化系数，**绝对不能改**，
> 改了会让网络输出整体失真。运行时用 `YOPO_MAX_VEL` 改 `velocity` 即可，它在
> `yopo_hardware_main.py` 里于构造 `YopoNet` 之前写入 `cfg`。

> 2 m/s 是 **YOPO 专属**上限，放在桥接层；飞控节点本身放宽到 5 m/s，这样手动
> WASD、V1 虚拟摇杆等仍然可以飞得更快。

## 仿真调参（SITL，2026-11-05）

实机调参一次起落要 10 分钟还得换电池，所以这套参数是在仿真里扫出来的，**相机参数
和实机一致**才有效：

| 项 | 实机 | 仿真 |
|---|---|---|
| 深度分辨率 | 480×270 | 480×270（`run_sim_camera.sh` 用 overlay 改 x500_depth 模型） |
| HFOV | 88.7° | 88.7°（`CAM_HFOV_DEG`） |
| 帧率 | 30 | 30（相机模型 update_rate） |
| 深度单位 | 16UC1 毫米 → 桥接 ×0.001 | 32FC1 米 → 桥接 ×1.0 |
| 桥接重映射 | 88.7° → 90°×60° / 160×96 | 同 |

```bash
# 终端 1：SITL + 深度相机 + 障碍物世界（domain 42）
cd ~/drone_ws
HEADLESS=1 PX4_GZ_WORLD=yopo_obstacles \
  GZ_EXTRA_RESOURCE_PATH=~/yopo_px4_ws/worlds ./run_sim_camera.sh

# 终端 2：YOPO 栈（domain 42，参数与实机同一套默认值）
cd ~/yopo_px4_ws && ./scripts/start_yopo_stack.sh

# 终端 3：一次完整用例（起飞 → 给目标 → 记录 → 指标 → 降落）
cd ~/drone_ws && ./tools/yopo_tune.sh --alt 2 --goal 0,9 --relative --duration 30 --csv /tmp/trace.csv
```

> 终端 3 一定要用 `tools/yopo_tune.sh`：`quadrotor_msgs`（YOPO 的
> `PositionCommand`）来自 `~/YOPO/Controller/install`，**不在**
> `drone_ws/install` 里。直接 `source install/setup.bash && python3
> tools/yopo_tune.py` 会报 `ModuleNotFoundError: No module named
> 'quadrotor_msgs'`。包装脚本依次 source `/opt/ros/humble`、YOPO Controller、
> drone_ws 三个环境再执行，`ROS_DOMAIN_ID` 默认 42（`YOPO_DIR` 可覆盖）。

`tools/yopo_tune.py` 打印的指标（用来判断"卡不卡"和"准不准"）：

| 指标 | 含义 | 调好后的量级 |
|---|---|---|
| `stutter_per_s` | 速度"掉下去又爬回来"的次数/秒 | **< 0.3**（修前 2.4–3.2） |
| `track_rms` | 与 YOPO 参考位置的偏差 RMS | **< 0.05 m** |
| `path_ratio` | 路径长度 / 直线距离（1.0 = 直飞） | **1.05–1.2** |
| `cmd_max` | 命令速度模最大值 | 必须 ≤ 2.0 |
| `alt_drift` | 全程高度波动 | < 1 m |

### 仿真里踩到的三个坑

1. **仿真相机和实机不一致**：x500_depth 默认 320×240 / 73°，等于让策略看一个
   完全不同的世界，调出来的速度没有意义。`run_sim_camera.sh` 现在用 overlay 模型
   直接渲染 480×270 / 88.7°，并把没用的 RGB 相机关掉（Jetson 没有 NVIDIA EGL，
   Gazebo 走 Mesa 软件渲染，少渲染一个相机 RTF 从 0.41 提到 0.54）。
2. **SITL 和实机抢同一个 mavsdk_server**：两个 `drone_px4_node` 都用默认 gRPC
   端口 50051，第二个起不来就静默连到第一个的 server 上——SITL 里看到的是
   **真机**的状态（`armable=false`、高度 12 m、`global_position_ok=false`），
   飞不起来。现在 `drone_px4_node` 有 `mavsdk_server_port` 参数，`sitl.yaml`
   用 **50041**。
3. **障碍物世界没生效**：`run_sim_camera_obstacles.sh` 导出了
   `GZ_EXTRA_RESOURCE_PATH`，但 `run_sim*.sh` 从来没读过它，世界一直悄悄退回
   `default`。现在两个脚本都把它拼进 `GZ_SIM_RESOURCE_PATH`。

> SITL 的 GPS 质量门也需要放宽（`build/px4_sitl_default/etc/init.d-posix/px4-rc.params`
> 里加了 `EKF2_GPS_CHECK=245`、`EKF2_GPS_CTRL=7`），否则 SITL 永远
> `Preflight: GPS Horizontal Pos Drift too high`、`armable=false`。

### "一卡一卡"的真正原因

YOPO 的策略节点按深度帧（30 Hz）重新规划，`ctrl_time` 每帧从 0 开始，而
`/drone/cmd_vel` 是 50 Hz 输出的——所以命令速度是一串**阶跃**，PX4 的速度环跟
不上 30 Hz 的台阶，看起来就是一顿一顿。修法是桥接对命令做一阶低通（0.15 s）+
加速度限幅（2 m/s²）；实测抖动从 2.4–3.2 次/秒降到 **0.02–0.21 次/秒**。

参考位置本身几乎贴着机体走（`p_ref − p_now` 只有几厘米），所以 kp 项几乎没有
作用，真正的推力来自 `v_ref`——这也是为什么 `velocity` 参数对速度的影响这么大。

## 实测（2026-10-25，本机）

| 项目 | 值 |
|---|---|
| D435i 深度 | **480×270**、`16UC1`（毫米）、30 fps（7.8 MB/s） |
| 深度内参（480×270） | fx=fy=245.55、cx=239.06、cy=135.09 → **HFOV 88.7°、VFOV 57.6°** |
| 桥接深度重映射 | 480×270 `88.7°` → 160×96 `90°×60°`（几乎只是缩放） |
| `/sim/odom` | 20 Hz（跟随 `/drone/telemetry/odometry`，2026-11-05 由 10 Hz 提高） |
| `/depth_image` | 24–30 Hz（等同相机深度帧率） |
| `/drone/cmd_vel` | ~50 Hz（`publish_rate_hz`） |
| YOPO 栈 CPU | ~1.3 核 + GPU 约 34% |
| 内存 | 栈运行时可用内存 ~0.27 GB（整机 3.6 GB，已用 swap） |

### 为什么用 480×270 而不是 640×480

| 深度档位 | 数据量 | HFOV | 对比 YOPO 训练的 90°×60° |
|---|---|---|---|
| 848×480 @30 | 24.4 MB/s | 88.7° | 吻合，但最费带宽 |
| 640×480 @30 | 18.4 MB/s | 78.3° | 横向少 12°，被桥接拉伸 |
| **480×270 @30** | **7.8 MB/s** | **88.7°** | **吻合** |
| 424×240 @30 | 6.1 MB/s | 88.7° | 吻合，但**只有 USB3 才有** |
| 256×144 @90 | 6.6 MB/s | ~90° | 无法选 30 fps |

D435i **没有** 320×160 / 160×120 深度档，最小是 256×144（且只给 90/300 fps）。
480×270 同时满足“带宽降到 1/3”“视场贴合训练分布”，而且是 **USB2 和 USB3 都支持**的
唯一低带宽 16:9 档位——为了避开 GPS 干扰，相机要跑 USB2，而 USB2 下没有 424×240。
换档位时**必须同步改 `YOPO_DEPTH_HFOV_DEG`**，否则 FOV 重映射会把画面压扁。

只有和 VINS 共用相机时才退回 640×480（VINS 标定锁死 IR 640×480），
此时桥接自动改用 78.3°：`YOPO_CAMERA_SHARE_VINS=1`。


端到端验证：网页下发目标 `(5, 0, 2)` → 桥接日志 `operator goal received` →
`/drone/cmd_vel` 由全零变为非零 → 面板判定 `ACTIVE / YOPO 正在输出`。

## 关键约束：深度与 IR 立体必须同分辨率

D435i 的深度和 IR1/IR2 来自同一个立体模块，**一次只能跑一种模式**。如果按
「深度 848×480 + IR 640×480」去启动：

- 驱动日志看起来完全正常（`Open profile: Depth Z16 848x480` + `RealSense Node Is Up`），
  也没有任何报错；
- 但 `/camera/camera/depth/image_rect_raw`、`depth/camera_info`、`depth/metadata`
  全部 **0 Hz**——一帧都不出。

实测（2026-10-30，本机）：

| 配置 | infra1 | infra2 | depth |
|---|---|---|---|
| depth 848×480 + infra 640×480 | 30 Hz | 30 Hz | **0 Hz** |
| depth 640×480 + infra 640×480 | 24 Hz | 24 Hz | **26 Hz** |

VINS 的标定要求 IR 必须是 640×480，所以深度也钉在 640×480。两个启动器都已改成
`depth_module.depth_profile:=640,480,30` + `depth_module.infra_profile:=640,480,30`。

代价：640×480 深度的 HFOV 是 78.3°（848×480 是 88.7°），所以桥接的
`depth_source_hfov_deg` 必须是 **78.3**，否则 FOV 重映射会把画面压扁。

## 相机归属

D435i 只能被一个进程占用：

- **YOPO 单独用**（默认）：只开深度 480×270，不开 IR、不开相机 IMU——这些只有 VINS
  需要，开着会让 USB3 流量从 ~6 MB/s 涨到 ~37 MB/s。同时打开 IR 投影
  （`emitter_enabled 1`），白墙/玻璃的深度明显更实。
- **和 VINS 共用**：`YOPO_CAMERA_SHARE_VINS=1`，此时回到
  深度 640×480 + IR1 + IR2 + IMU，桥接自动把 FOV 源改成 78.3°，并把投影关掉
  （VINS 标定是按关投影做的）。
- 两个启动器都会先检查相机是否已在发布，有就复用，没有才自己启动；独占设备的情况下
  第二个进程打开会 EBUSY，还会把正在跑的相机一起拖死。
- 有 VINS 时深度和 IR 必须是同一种模式（848×480 深度 + 640×480 IR = 0 Hz，见上节）。

> ⚠️ 但是：**相机一开始推流，GPS 就会被压制**（实测星数 17 → 0，拔掉相机立刻恢复），
> 详见 [gps_positioning.md](gps_positioning.md#相机一推流gps-就归零2026-11-05-实测)。
> 也就是说「GPS 定位 + YOPO」目前还**不能同时用**，先按那份文档排查干扰。



## 定位配置

### 当前（2026-11-04 起）：只飞室外，纯 GPS

飞控常驻 `gps` 预设，VINS 完全退出定位链路：

| 参数 | 值 | 含义 |
|---|---|---|
| `EKF2_GPS_CTRL` | `7` | GPS 提供水平位置 + 高度 + 三维速度 |
| `EKF2_EV_CTRL` | **`0`** | 外部视觉完全关闭：**即使 VINS 被启动，PX4 也一律忽略** |
| `EKF2_HGT_REF` | `1` | 高度基准 = GPS（`@reboot_required`） |
| `EKF2_BARO_CTRL` | `1` | 气压计仍参与高度融合 |
| `COM_ARM_WO_GPS` | `1` | 允许无星解锁（但无星时不会有位置估计） |

使用要点：

- **必须先在室外拿到 GPS fix 再解锁**。室内上电时没有位置估计，
  `global_position_ok=false`、`armable=false`、`relative_altitude_m=0`，这是正常的，
  不是故障。
- 上电时的 EKF 高度零点取决于当时有没有星。**室内上电再搬到室外**时，要等 fix
  建立、`global_position_ok` 变 true 之后再起飞；否则高度基准可能是错的。
- 起飞前看 `/drone/state`：`global_position_ok=true`、`local_position_ok=true`、
  `armable=true`，飞行模式显示 `HOLD`（= 定点）。

要再启用室内 VINS 或混合，用页面按钮 `REBOOT · VINS ONLY` / `REBOOT · GPS+VINS`
（分别对应 `vins`/`hybrid` 预设），细节见 [vins_px4.md](vins_px4.md)。

「有星但进不了定点」「`takeoff` 报 `COMMAND_DENIED`」按
[gps_positioning.md](gps_positioning.md) 排查。

### 历史：2026-10-30 用 hybrid 时踩过的坑

- **`vins`/`indoor` 预设会把 `EKF2_GPS_CTRL` 设成 0**，即 GPS 在 EKF2 里被彻底关掉。
  这时就算 GPS 搜星正常、指示灯正常，也永远进不了定点模式（GPS 从未参与定位），
  而且「重启飞控」也不会恢复——参数是持久的，重启只是重新读它。这就是 2026-10-30
  户外「GPS 灯闪、进不了 Position」的原因。
- **`EKF2_HGT_REF=1`（GPS 基准）在无星环境会让高度基准缺失**，本地 z 漂到 -57 m。
  用气压计基准（`hybrid`）可以规避，但气压计自身在室内会漂（见下节）。

### 参考：气压计基准在室内会漂（当前不飞室内）

气压计基准（`EKF2_HGT_REF=0`）在室内会漂：2026-10-30 实测，飞控重启把零点归到
0.02 m 之后**静置 47 分钟**，EKF 本地 z 一路涨到 **5.57 m**（VINS 静止时 z 仍是
0.000）。原因是开关门/空调/风压造成几十帕的环境气压变化，室内没有 GPS 高度来
反推气压计零偏，只能一路跟下去。短程飞行大约是 1 m 量级，久悬停会比较明显。

所以：

| 场景 | 预设 | 高度来源 |
|---|---|---|
| 室外（GPS + YOPO）**当前** | `gps` | GPS 高度，无星时不飞 |
| 室外、想同时保留 VINS | `hybrid` | 气压计 + GPS 高度互相纠正 |
| 室内长时间悬停（纯 VINS） | `indoor` | VINS 垂直位置（**暂不启用**） |

`indoor` 预设同时把 `EKF2_GPS_CTRL` 关成 0，用完之后一定要切回来（页面上的
`REBOOT · GPS ONLY`），否则回到室外还是进不了定点。



## 资源与注意事项

- 整机只有 3.6 GB 内存，YOPO 栈跑起来后可用内存只剩 ~0.27 GB，并已在使用
  swap。真飞前建议关掉浏览器、`gnome-update-notifier` 等桌面进程。
- YOPO 与 VINS 同时跑会更紧张（实测 6 核里约 3.3 核 + GPU 34%，VINS 输出从 18 Hz
  掉到 11 Hz）；默认不开 VINS 自启动，靠 GPS。
- 启动 YOPO **不会**解锁、起飞或进入 offboard；仍需按正常流程。
- 停止 YOPO：`/drone/cmd_vel` 停止刷新，`drone_px4_node` 的 300 ms 看门狗发零速，
  飞行器原地悬停；要落地就再按 LAND。
- 首次实机测试请拆桨或系留，验证「断流 → 零速 → 自动降落」。
