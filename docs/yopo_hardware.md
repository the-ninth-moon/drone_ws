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
| **规划** | `~/YOPO/YOPO/config/traj_opt.yaml` | `velocity` | 默认 **3.0**（`YOPO_MAX_VEL` 覆盖） |
| 桥接 | `yopo_px4_bridge` | `max_speed_m_s` | **2.0**（矢量模，`YOPO_MAX_SPEED` 覆盖） |
| 飞控节点 | `hardware.yaml` | `max_speed_m_s` | **5.0**（每轴 + 矢量模，所有客户端的公共上限） |
| 桥接 | `yopo_px4_bridge` | `max_yaw_rate_rad_s` | 1.5（`YOPO_MAX_YAW_RATE`） |
| 飞控节点 | `hardware.yaml` | `max_yaw_rate_rad_s` | **1.5**（手动飞行用，与 SITL 一致） |

**YOPO 自己的速度配置是 `traj_opt.yaml` 里的 `velocity`**（注释写明 "velocity in
testing (modifiable)"）。`policy/primitive.py` 的换算关系：

```python
ratio        = velocity / vel_max_train        # 测试时
vel_max      = ratio * vel_max_train           # = velocity
acc_max      = ratio² * acc_max_train          # 速度降 N 倍，加速度降 N² 倍
segment_time = sgm_time / ratio                # 轨迹在时间上被拉长
```

所以它不是一个纯粹的「速度上限」，而是**整体时间尺度缩放**：

| `velocity` | `vel_max` | `acc_max` | 单段时长 | 效果 |
|---|---|---|---|---|
| 6.0（训练值） | 6.0 | 6.0 | 1.67 s | 原始动态 |
| 2.0（默认） | 2.0 | 0.67 | 5.0 s | 温和 |
| 1.0 | 1.0 | **0.17** | 10.0 s | 极慢，实测参考速度只有 0.005 m/s |

> `vel_max_train` / `acc_max_train` 是网络训练时的归一化系数，**绝对不能改**，
> 改了会让网络输出整体失真。运行时用 `YOPO_MAX_VEL` 改 `velocity` 即可，它在
> `yopo_hardware_main.py` 里于构造 `YopoNet` 之前写入 `cfg`。


实测：把目标点设到 100 m 外（原本会让桥接饱和到 3 m/s），`/drone/cmd_vel` 的
**最大速度模 = 1.0000 m/s**，符合预期。

> 1 m/s 是 **YOPO 专属**限制，放在桥接层；飞控节点本身放宽到 5 m/s，这样手动
> WASD、V1 虚拟摇杆等仍然可以飞得更快。要调整只改桥接的 `YOPO_MAX_SPEED`
> （默认 1.0），不影响其他客户端；
> 需要更高/更低的手动上限才改 `hardware.yaml` 的 `max_speed_m_s`。

> 节点侧原来只做逐轴钳位，三轴同时给满时合成速度可达 √3 ≈ 1.73 m/s；现在改成
> 逐轴 + 矢量模双重钳位，`max_speed_m_s` 才是一个真正的速度上限。

## 组件

| 位置 | 作用 |
|---|---|
| `run_yopo_hardware.sh`（本仓库） | 用实机域（`ROS_DOMAIN_ID=0`）调用 overlay 的硬件启动器 |
| `~/yopo_px4_ws/scripts/start_yopo_hardware.sh` | 相机 → 桥接 → 策略节点；复用已在跑的相机 |
| `~/yopo_px4_ws/scripts/yopo_hardware_main.py` | 硬件 settings（`env='simulation'`、`visualize=False`），**不改 YOPO 源码** |
| `~/yopo_px4_ws/src/.../bridge_node.py` | 深度单位换算、FOV 重映射、`PositionCommand → /drone/cmd_vel`、安全兜底 |
| `drone_manager/systemd/drone-yopo.service` | user unit，`Restart=on-failure`，**不随开机启动** |
| `drone_manager/config/tasks.json` | 任务 `yopo_hardware`（`autostart_allowed: false`） |
| `tools/drone_web/yopo_*.py` | 网页面板：状态、启停/重启、目标点 |

## 部署与运行

```bash
# 1. 安装/刷新 unit（新增了 drone-yopo.service，必须重跑一次）
cd ~/drone_ws && ./drone_manager/scripts/install

# 2. 飞控就绪并已起飞进入 offboard 后，再启动自主飞行栈
./drone_manager/scripts/drone-manager start yopo_hardware
# 或网页 http://127.0.0.1:8000 的「YOPO 自主飞行」面板

# 3. 下发目标（本地 ENU，米）——也可以直接点网页地图
~/yopo_px4_ws/scripts/send_goal.sh 5 0 2
```

## 安全门：没有目标点就不动

YOPO 一拿到 odom + 深度就会开始跟踪它配置里的默认目标（`[50,0,2]`）。实机启动器
给桥接加了 `require_goal:=true`：

> **在收到 `/move_base_simple/goal` 之前，桥接只发零速度。** 收到后日志打印
> `operator goal received (...)` 才开始转换 YOPO 的命令。

另外桥接自带：参考/里程计/深度断流 → 立即零速，5 s 后调用 `/drone/control/land`
（仅在确认离地时）。

## 实测（2026-10-25，本机）

| 项目 | 值 |
|---|---|
| D435i 深度 | **480×270**、`16UC1`（毫米）、30 fps（7.8 MB/s） |
| 深度内参（480×270） | fx=fy=245.55、cx=239.06、cy=135.09 → **HFOV 88.7°、VFOV 57.6°** |
| 桥接深度重映射 | 480×270 `88.7°` → 160×96 `90°×60°`（几乎只是缩放） |
| `/sim/odom` | 10 Hz（跟随 `/drone/telemetry/odometry`） |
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
