# VINS-Fusion 接入 PX4（机载侧）

> **当前状态（2026-11-04）**：VINS 暂缓，只飞室外。飞控已切到 `gps` 预设
> （`EKF2_EV_CTRL=0`、`EKF2_GPS_CTRL=7`、`EKF2_HGT_REF=1`），VINS 自启动关闭，
> 即使误启动 PX4 也会忽略外部视觉。要恢复请看文末的预设对照表。

## 结论

机载侧不需要 MAVROS、`MicroXRCEAgent`、`px4_msgs`，也不需要第二条串口或
mavlink-router。`drone_px4_node` 已经在 `/dev/ttyACM0` 上拥有唯一的 MAVSDK 连接，
本方案用 MAVSDK 的 `mocap.set_odometry()` 在同一条链路上发送 MAVLink `ODOMETRY`，
PX4 的 EKF2 会把它当作 external vision（EV）。

```text
D435i IR 双目 + IMU
        │  /camera/camera/infra1|2, /camera/camera/imu
        ▼
VINS-Fusion (vins_node)                         ~30 Hz
        │  /odometry   (nav_msgs/Odometry, IMU body pose + velocity)
        ▼
drone_px4_node  VisionBridge
        │  1. VIO 世界系 -> PX4 本地 NED 的一次性对齐
        │  2. IMU 安装旋转 C: VIO/IMU body -> 机体系 FRD
        │  3. MAVSDK mocap.set_odometry(frame_id=LOCAL_FRD)
        ▼
PX4 EKF2  (EKF2_EV_CTRL)
```

诊断输出：`/drone/telemetry/vision`（ROS ENU/FLU，和 `/drone/telemetry/odometry`
同一约定，可直接在 RViz/plot 里对比）。

## 机载代码改动

| 文件 | 作用 |
|---|---|
| `src/drone_px4_node/drone_px4_node/vision_transform.py` | 四元数/旋转矩阵、VINS→NED/FRD、安装旋转、对齐 |
| `src/drone_px4_node/drone_px4_node/vision_bridge.py` | 订阅 VIO、对齐、限速、协方差、`mocap.set_odometry` |
| `src/drone_px4_node/drone_px4_node/node.py` | 在唯一 MAVSDK 节点里挂载 `VisionBridge` |
| `src/drone_bringup/config/hardware.yaml` | `vision_*` 参数（默认已启用，PX4 参数为 0 时不会生效） |
| `run_vins_hardware.sh` | 用实机域（`ROS_DOMAIN_ID=0`）启动 VINS |
| `tools/vins_mount_calibrate.py` | 手动转动无人机，自动求安装旋转 `C` |
| `tools/vins_px4_params.py` | 读/写 PX4 的 `EKF2_EV_*` 参数（默认只读） |

> VINS 侧代码没有改。`/camera_pose` 只有位姿、没有速度，因此桥接默认订阅
> `/odometry`（IMU body 位姿 + 世界系速度）。

## 坐标系与对齐（重要）

VINS 的 `/odometry` 是：

- 位置：D435i IMU 在 VINS 世界系中的位置；
- 姿态：IMU body → VINS 世界系；
- 速度：VINS 世界系。

PX4 要的是 body FRD → local NED。两者之间只差一个**固定安装旋转**

```text
C = R_bodyFRD_from_IMU
```

以及一个**一次性对齐**（VIO 世界系 → PX4 NED）。桥接在无人机静止、且 PX4 报告
`landed` 时取一对样本，计算并锁定：

```text
A = R_px4_ned_frd * C * R_vio_imu_world^T
p_offset = p_px4_ned - A * p_vio
```

之后每帧：

```text
p_ned       = A * p_vio + p_offset
R_ned_frd   = A * R_vio_imu * C^T
v_body_frd  = R_ned_frd^T * A * v_vio
```

这样 PX4 原有的航向基准（磁罗盘/GPS）不会因为 VIO 启动而跳变。飞行中不会重新
对齐；只有落地后 VIO 重启/时间戳跳变，或调用
`/drone/control/vision_reset` 才会重新对齐。

### 安装旋转 `C` 的默认值

`hardware.yaml` 默认：

```yaml
vision_mount_rpy_deg: [90.0, 0.0, 90.0]
```

对应 **D435i 朝前、水平安装**：RealSense IMU 轴是 `x 右 / y 下 / z 前`，
机体系是 `x 前 / y 右 / z 下`，所以是 `Rz(90°) * Rx(90°)`。

如果相机是朝下、倒装或带俯仰角，这个值必须改。**不要靠猜**：

```bash
# 1) 实机节点常驻（drone-hardware.service 已运行），VINS 已启动
./run_vins_hardware.sh

# 2) 另开终端（同一 ROS_DOMAIN_ID=0）
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/vins_mount_calibrate.py

# 3) 按提示用手转动无人机（桨叶拆掉、未解锁）：
#    偏航 ±90°，横滚 ±60°，俯仰 ±45°，约 20 秒
```

脚本会遍历安装候选，给出 RMS 姿态残差最小的 `vision_mount_rpy_deg`。把它写回
`hardware.yaml`，然后重启 `drone-hardware.service`。残差应小于约 5°；明显更大
说明时间戳或 IMU 对应关系有问题。

> 如果脚本打印 `WARNING: VINS position diverged` / `RESULT UNRELIABLE`，说明手转
> 过程中 VINS 丢失跟踪（快速转动、弱纹理、弱光都可能触发）。先重启 VINS，再到
> 有纹理、光照良好的位置以约 30°/s 慢速转动重跑；**这一次的结果不要用于飞行**。
> 桥接也有运行期保护：VIO 跳变/超范围时会停止喂 EV，不会让 PX4 跟着跑飞。

## `hardware.yaml` 参数

全部参数都在 `drone_px4_node` 上，`ros2 param list` 可见。

| 参数 | 默认 | 说明 |
|---|---|---|
| `vision_enabled` | `true` | 总开关；VINS 没跑时桥接只等待，不发送 |
| `vision_topic` | `/imu_propagate` | VINS 的 IMU body 位姿；`/imu_propagate` 是 IMU 传播态（~200 Hz），`/odometry` 是优化态（每帧一次，受相机 30 fps 限制） |
| `vision_mount_rpy_deg` | `[90,0,90]` | `C`，必须用标定工具确认 |
| `vision_position_std_m` | `0.05` | ODOMETRY 位置标准差 |
| `vision_roll_pitch_std_deg` / `vision_yaw_std_deg` | `1` / `2` | 姿态标准差 |
| `vision_velocity_std_m_s` | `0.10` | 速度标准差 |
| `vision_quality_percent` | `100` | ODOMETRY `quality` 字段 |
| `vision_max_age_s` | `0.35` | 超过则判定 VIO 流过期（仅用于状态报告） |
| `vision_max_rate_hz` | `30` | 发给 PX4 的上限 |
| `vision_alignment_speed_m_s` | `0.20` | 对齐时 PX4 速度必须低于此值 |
| `vision_require_landed_for_alignment` | `true` | 只在落地时对齐（推荐） |
| `vision_alignment_position_mode` | `"zero"` | `"zero"` 始终用 EKF 原点（无 GPS/EV 时 PX4 位置可能漂移）；`"px4"` 仅在确认 PX4 本地位置有效时使用 |
| `vision_realign_gap_s` | `2.0` | VIO 断流超过此值且已落地 → 重新对齐 |
| `vision_debug_topic` | `/drone/telemetry/vision` | 映射后的诊断里程计 |
| `vision_dry_run` | `false` | `true` = 只计算/发布，不发给 PX4（台架验证用） |
| `vision_max_position_jump_m` | `2.0` | 单帧位置跳变超过此值 → FAULT，停喂 EV |
| `vision_max_position_m` | `30.0` | 离对齐原点超过此值 → FAULT |
| `vision_max_speed_m_s` | `5.0` | VIO 速度超过此值 → FAULT |

> PX4 的 `EKF2_EV_NOISE_MD=0`（默认）时，EKF 使用自己的
> `EKF2_EVP_NOISE/EKV_NOISE/EVA_NOISE`，ODOMETRY 里的协方差只做下限。需要严格
> 使用消息协方差时把 `EKF2_EV_NOISE_MD` 设为 1。

### 输出频率与算力（2026-10-23 实测，6 核 A78AE）

VINS 有两个可用输出：

| 话题 | 内容 | 实测频率 |
|---|---|---|
| `/odometry` | 优化后的状态，每处理一帧发一次 | **13 Hz（单线程）/ 18–23 Hz（多线程）** |
| `/imu_propagate` | 两次优化之间的 IMU 传播态，位置/姿态/世界速度 | **~200 Hz** |
| `/camera/camera/infra1/image_rect_raw` | 相机输入 | 30 fps |

> 相机同时开深度时（给 YOPO 用），`depth_module.depth_profile` **必须**和
> `infra_profile` 一样是 `640,480,30`。D435i 的深度和 IR 共用一个立体模块，
> 只能跑一种模式：深度写成默认的 848×480 时驱动不报错、日志显示 profile 已打开，
> 但深度话题 **一帧都不发**（实测 0 Hz）。`start_vins.sh` 已固定为 640×480。
> 详见 [yopo_hardware.md](yopo_hardware.md#关键约束深度与-ir-立体必须同分辨率)。

`/odometry` 的**物理上限就是相机帧率（30 Hz）**，不可能到 50 Hz。改动前它只有
13 Hz，原因是估计器单线程串行、每帧约 77 ms，30 fps 的图只能处理 13 帧。
整体 CPU 当时只用了 32%，所以瓶颈是**串行**而不是算力。

`~/vins_ws/.../config/d435i_ir_stereo_imu_no_emitter/d435i_stereo_imu_config.yaml`
的两处改动（VINS 侧，不在本仓库）：

```yaml
multiple_thread: 0     # 2026-10-30 从 1 改回 0，见下面的崩溃记录
max_solver_time: 0.02  # 原 0.04，单帧就超过 33 ms 预算
```

### ⚠️ `multiple_thread: 1` 在高负载下会崩（2026-10-30）

与 YOPO 同时运行时（6 核里 VINS ~1.2 核 + YOPO ~1.3 核 + 浏览器），单帧求解从
25 ms 涨到 **42→78→110 ms**（预算 20 ms），左右目时间戳错开 67 ms 开始丢帧，然后
估计器直接 abort：

```
F1030 Check failed: size == existing_size
Tried adding a parameter block with the same double pointer, 0xaaaab1e88120, twice,
but with different block sizes. Original size was 9 but new size is 7
*** Check failure stack trace: *** [ros2run]: Aborted
```

9 是 `SIZE_SPEEDBIAS`、7 是 `SIZE_POSE`，即滑窗/边缘化的参数块状态在超时求解
之后被复用错乱（VINS-Fusion 的上游缺陷）。

**压测对比（同样负载：VINS + YOPO + 浏览器）**

| `multiple_thread` | 结果 | `/odometry` |
|---|---|---|
| `1` | **6 分钟 abort** | 11 Hz |
| `0` | **18 分钟无异常**（人为停止） | 8–13 Hz |

所以默认改为 `0`。代价比看上去小：PX4 的 EV 源是 `/imu_propagate`（30 Hz），
定位环路的更新率不变，变的只是优化态的新鲜度。

**结论：VINS 与 YOPO 不要同时跑。** 室外按默认「GPS + YOPO」飞，室内单独飞 VINS。

因此 PX4 的 EV 源改用 `/imu_propagate`、`vision_max_rate_hz: 30`：**实测 PX4
拿到 ~27 Hz 的 EV**（延迟 ~10 ms），优化器仍以 ~20 Hz 修正它。30 Hz 足够 EKF2，
50 Hz 只是余量，而且更费 CPU，所以默认取 30。

桥接原来对每个 VIO 样本都做 numpy 映射；`/imu_propagate` 是 ~200 Hz，等于白算
6/7。现在限流门提前到 numpy 之前，`drone-hardware.service` 从 ~81% 降到 ~67%。

**整机 CPU 实测（30 Hz，6 核 A78AE）**

| 占用方 | CPU |
|---|---|
| `drone-vins.service` | ~200–218% |
| `drone-hardware.service` | ~67–72% |
| `drone-legacy-web.service` | ~27% |
| `drone-v1-hardware.service` | ~14% |
| Chromium（开着本页面） | ~125% |
| 其余桌面/系统 | ~50–80% |
| **空闲** | **~0.9–1.0 核（约 16%）** |

也就是说飞控这一套约占 3.3 核，浏览器占 1.25 核，真正空余只有 1 核左右。关掉浏览器
或跑 headless 可以再多出 ~1.2 核。VINS 是最大头，若要显著省 CPU 只能降特征数或
用 `/odometry`（~20 Hz，CPU 回到 ~36%）。

> `/drone/telemetry/vision` 曾经被硬限流到 10 Hz，会让人误判“只转发了 10 Hz”；
> 现在它按 `vision_max_rate_hz` 发布，可以直接当作真实发送速率看。

## PX4 参数（必须改）

用脚本读写（默认只读，`--apply` 才写）：

```bash
# 当前值
python3 tools/vins_px4_params.py

# 室内 / 无 GPS：VIO 作为位置+高度+航向基准
python3 tools/vins_px4_params.py --preset indoor --apply

# 室外 / GPS 可用：VIO 只辅助位置和速度，GPS 保留高度和航向基准
python3 tools/vins_px4_params.py --preset outdoor --apply
```

脚本通过正在运行的 `drone_px4_node` 的 `mavsdk_server`（`localhost:50051`）读写，
不会抢占串口。

### 室内预设（无 GPS，推荐首次试飞）

| 参数 | 值 | 说明 |
|---|---|---|
| `EKF2_EV_CTRL` | `15` | 水平位置 + 垂直位置 + 速度 + 航向都用 EV |
| `EKF2_HGT_REF` | `3` | 高度基准 = Vision；**`@reboot_required`，改完必须重启飞控** |
| `EKF2_GPS_CTRL` | `0` | 没有 GPS 时关掉，避免 EKF 等 GPS |
| `EKF2_EV_DELAY` | `0.02` | VINS 处理延迟，按实测调整（见下） |
| `EKF2_EV_QMIN` | `0` | 不按 quality 过滤 |
| `EKF2_EV_NOISE_MD` | `0` | 用参数噪声 |
| `EKF2_EVP_NOISE` / `EKF2_EVV_NOISE` / `EKF2_EVA_NOISE` | `0.05` / `0.10` / `0.05` | 位置 m、速度 m/s、姿态 rad |
| `EKF2_EV_POS_X/Y/Z` | `0/0/0` | 相机/IMU 相对重心的位置，机体系 FRD（m） |
| `COM_ARM_WO_GPS` | `1` | 允许无 GPS 解锁（当前已是 1） |
| `COM_OBL_RC_ACT` | `4` | Offboard 丢失 1 s（`COM_OF_LOSS_T`）后转 **Land** |
| `SYS_HAS_MAG` | `1` | 当前已是 1 |

> 实机固件是 **PX4 1.17.0**（本机源码 1.14.3 仅作参考）。1.17 没有
> `COM_POSCTL_NAVL`；位置精度相关的参数是 `COM_POS_LOW_ACT` / `COM_POS_LOW_EPH` /
> `COM_POS_FS_EPH`，EV 相关还有 `EV_TSK_RC_LOSS` / `EV_TSK_STAT_DIS`。这些默认值
> 尚未在 1.17 文档上核对，不要盲改；先保持默认，用台架断流测试确认实际行为。

### 室外预设

| 参数 | 值 |
|---|---|
| `EKF2_EV_CTRL` | `7`（位置 + 速度，不用 EV 航向） |
| `EKF2_HGT_REF` | `1`（GPS） |
| `EKF2_GPS_CTRL` | `7` |

`EKF2_HGT_REF` 修改后必须重启 PX4（可以断电重启，或用
`tools/vins_px4_params.py --preset outdoor --apply --reboot`，脚本会拒绝在解锁/空中时重启）。
`drone_px4_node` 的 USB 重连逻辑会自动恢复。

### 只用 GPS（不接机载电脑）

室内预设把 GPS 整个关掉了（`EKF2_GPS_CTRL=0`），高度基准也设成了 Vision
（`EKF2_HGT_REF=3`）。如果这次不启动机载电脑、没有 VINS，EKF2 拿不到任何位置或
高度来源，PX4 会**无法进入 Position（定点）模式**，通常还伴随 `armable=false`。

切回纯 GPS：

```bash
python3 tools/vins_px4_params.py --preset gps --apply --reboot
```

等价于 `EKF2_GPS_CTRL=7`、`EKF2_HGT_REF=1`、`EKF2_EV_CTRL=0`。`EKF2_HGT_REF` 是
`@reboot_required`，**必须重启飞控**才生效；`--reboot` 会拒绝在解锁/空中执行。
不接机载电脑时也可以用 QGC 直接改这三项再重启。

> 下次要用 VINS 时，重新执行 `--preset indoor --apply --reboot`。两个方向切换都要
> 重启飞控，因为 `EKF2_HGT_REF` 需要重启。

### 同时支持 GPS 与 VINS（hybrid）

EKF2 是融合滤波器，不是二选一开关：`EKF2_GPS_CTRL` 与 `EKF2_EV_CTRL` 里置位的
来源，**只要真的收到数据就会参与融合**。所以水平位置和三维速度天然就是「有 GPS
用 GPS、有 VINS 用 VINS、两者都有就一起融合」，不需要额外切换。

唯一不能自动切换的是**高度基准** `EKF2_HGT_REF`（`@reboot_required`）。参数说明
明确写着「多个高度源同时启用时，高度估计**总会收敛到**本参数选定的参考源」，而且
内核会强制打开该来源的融合位（`EKF2.cpp` 里的 `enabled by EKF2_HGT_REF` 告警）。
它只能四选一：

| `EKF2_HGT_REF` | 适用 | 缺该来源时 |
|---|---|---|
| `0` Baro | 两种场景都能飞（气压计始终存在） | 不会缺失 |
| `1` GPS | 室外为主 | 室内无 GPS → 高度基准缺失 |
| `3` Vision | 室内为主 | 室外无 VINS → 高度基准缺失 |
| `2` Range | 定高/降落 | 需要测距仪 |

一套参数两种场景都能飞（需要室内外通吃时用这一套）：

```bash
python3 tools/vins_px4_params.py --preset hybrid --apply --reboot
```

即 `EKF2_GPS_CTRL=7`、`EKF2_EV_CTRL=13`、`EKF2_HGT_REF=0`、`EKF2_BARO_CTRL=1`。
`COM_ARM_WO_GPS` 保持 1，否则室内无 GPS 时无法解锁。

`EKF2_EV_CTRL` 用 **13** 而不是 15：位 1（EV 垂直位置）不置位，VINS 的 z 不参与
融合，高度完全由气压计 + GPS 高度负责。VINS 的 z 在本机是已证实的分叉路径，
不要重新打开。

代价：室内高度**基准**是气压计，旋翼气流会让它漂一点；定高精度不如把基准设成
Vision。如果室内定高比「一套参数通吃」更重要，临时用 `--preset indoor`
（基准 = Vision），飞完切回来。

> ⚠️ `hybrid` 是唯一一套「GPS 与 VINS 都能工作」的配置。`gps` 预设关掉 EV，
> `vins`/`indoor` 预设把 `EKF2_GPS_CTRL` 设成 **0**（GPS 在 EKF2 里彻底关闭）。
> 用 `vins` 预设去飞室外，GPS 有没有星都没用——永远进不了定点模式，而且重启
> 飞控也不会恢复，因为参数是持久的。2026-10-30 户外那次「GPS 灯闪但进不了
> Position」就是这个原因。

### 只用 VINS 做水平定位（vins）

如果 VIO 的 z 不可靠，可以让 VINS **只负责水平**，高度完全交给气压计、GPS 关闭：

```bash
python3 tools/vins_px4_params.py --preset vins --apply --reboot
```

| 参数 | 值 | 说明 |
|---|---|---|
| `EKF2_EV_CTRL` | `13` | 位 0 水平位置 + 位 2 三维速度 + 位 3 航向；**位 1（垂直位置）不置位** |
| `EKF2_GPS_CTRL` | `0` | GPS 完全关闭（室内） |
| `EKF2_HGT_REF` | `0` | 高度基准 = 气压计（`@reboot_required`） |
| `EKF2_BARO_CTRL` | `1` | 气压计参与高度融合 |

注意 13 = 1+4+8，只排除了**垂直位置**；速度仍是三维的（VINS 的 vz 会作为速度观测
参与），航向也仍来自 VINS。要连航向都不要就用 `--ev-ctrl 5`；要彻底不用 VINS 的
垂直信息，只能把速度位也去掉（`--ev-ctrl 1`，一般不建议）。

没有 GPS 就没有 Home，`COM_ARM_WO_GPS=1` 与
`arm_require_global_position: false` 必须保持，否则无法解锁；同时不要依赖 RTL。

> `EKF2_EV_CTRL=15` 含 EV 航向位。VINS 不在时航向仍由磁罗盘提供（`EKF2_MAG_TYPE`
> 默认会使用磁罗盘）；EV 航向主要在没有可信磁环境（室内）时起作用。

### 相机安装位置 `EKF2_EV_POS_*`

如果 D435i 的 IMU 不在重心上，填入 IMU 相对重心的位置（机体系：x 前、y 右、z 下，米）：

```bash
python3 tools/vins_px4_params.py --ev-pos 0.10 0.00 -0.05 --apply
```

不确定时先保持 0；悬停时几厘米的杆臂误差可以接受，但会随着转动产生位置抖动。

## 启动顺序（实机）

```bash
# 1) 飞控节点常驻（开机自启或手动）
systemctl --user status drone-hardware.service
# 或
./run_hardware.sh

# 2) VINS（注意：走实机域 0，不要直接用 scripts/start_vins.sh）
./run_vins_hardware.sh
# 需要 RViz/回环/录像时：
./run_vins_hardware.sh --all

# 3) 观察对齐与转发（另一个终端，domain 0）
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic hz /odometry
ros2 topic hz /drone/telemetry/vision
ros2 topic echo /drone/state --once
```

### 用管理页启动（推荐）

VINS 已注册为 `drone_manager` 的固定任务 `vins_hardware`（unit：`drone-vins.service`）：

```bash
cd ~/drone_ws
./drone_manager/scripts/install            # 安装/刷新 unit（只需在更新后执行）
./drone_manager/scripts/drone-manager status vins_hardware
./drone_manager/scripts/drone-manager start vins_hardware
./drone_manager/scripts/drone-manager logs vins_hardware
```

也可以打开 `http://127.0.0.1:8090`，在“实机 VINS 外部视觉”卡片上直接启动、停止、重启、查看日志，或单独启用它的开机自启。安装脚本**不会**默认把 VINS 设为开机启动；需要时再打开：

```bash
./drone_manager/scripts/drone-manager autostart on vins_hardware
```

旧本地控制页（`./drone_web.sh`，unit `drone-legacy-web.service`）的维护区有三个
`⟳ REBOOT · …` 按钮，分别写入 `gps` / `hybrid` / `vins` 预设后再重启飞控：

```
⟳ REBOOT · GPS          只用 GPS
⟳ REBOOT · GPS+VINS     两者融合
⟳ REBOOT · VINS         VINS 只做水平定位（高度=气压计，GPS 关闭）
```

浏览器只传 profile 名（`gps`/`hybrid`/`vins`），参数值全在服务端白名单里；先写参数，
写入成功才重启；未连接、已解锁、空中都会被拒绝。

同一区域还有 `⟳ RESTART VINS`：它只执行固定的
`systemctl --user restart drone-vins.service`，不接受任何浏览器参数；空中会被拒绝，
落地后才可重对齐。该页本身也可以像其他实机任务一样，在管理页上单独设为开机启动。

`drone-vins.service` 会在 `vins_node` 退出后自动重启（`start_vins.sh` 对子进程死亡返回 0，所以 unit 用 `Restart=always`）。VINS 的详细日志仍在 `/tmp/opencode/vins_logs/`，管理页的“日志”按钮显示的是 unit 的标准输出。

VINS 通常需要一点运动激励才会进入 `NON_LINEAR` 并发布 `/odometry`。刚启动时桥接会打印：

```text
external vision waiting: ...
```

拿着无人机轻轻转动/平移（桨叶拆掉、未解锁），VINS 初始化后应看到：

```text
external vision aligned: mount_rpy=90/0/90 deg, px4_p0=(...), residual=0.0 deg, reset=0
external vision: 30.0 Hz to PX4, attitude residual 0.5 deg
```

在设置 `EKF2_EV_CTRL` 之前，PX4 会完全忽略这些 ODOMETRY，桥接日志仍会正常输出。
这是推荐的台架验证阶段。

## 台架验证（不飞）

1. `vision_dry_run: true`，重启 `drone-hardware.service`，确认
   `/drone/telemetry/vision` 的位姿与 VINS 一致、无 NaN、约 30 Hz。
2. 用手转动无人机，确认 `/drone/telemetry/vision` 的姿态与 PX4
   `/drone/telemetry/odometry` 同向、无镜像（这一步能发现 `C` 的符号错误）。
3. 用 `tools/vins_mount_calibrate.py` 复核安装旋转，残差 < 5°。
4. `vision_dry_run: false`，设置 `EKF2_EV_CTRL=15`（先不改 `EKF2_HGT_REF`），
   重启节点，确认 `/drone/state` 的 `local_position_ok` 仍为 true，且 PX4
   的位置随 VINS 平滑变化（无跳变、无持续漂移）。
5. 设置 `EKF2_HGT_REF=3` 并重启 PX4，确认 `relative_altitude_m` 跟随 VINS 的
   z（把无人机抬高 0.5 m 应看到约 +0.5 m）。
6. 最后才做系留/低空悬停；首次飞行建议在 1 m 以下、室内、有人看护。

## 本机验证记录（2026-10-21）

- 安装旋转：手转 630 对、35.2° 运动、VIO 位移 0.69 m、单帧跳变 0.05 m；
  最佳 `[90,0,90]`，RMS 2.40°（第二名 2.41°，结果明确）。
- EV 融合：假 VIO 向上 +0.1 m → PX4 本地高度 +0.098 m；位置差 <1 mm。
- 发散保护：假 VIO 瞬跳 10 m → `external vision FAULT`，EV 停发，PX4 位置保持 ~0；
  VINS 重启后自动重新对齐。
- 飞控固件：**PX4 1.17.0**；已设 `EKF2_EV_CTRL=15`、`EKF2_HGT_REF=3`、
  `EKF2_GPS_CTRL=0`、`COM_OBL_RC_ACT=4`。
- 手转后 PX4 曾报 `Preflight Fail: High Accelerometer Bias` /
  `horizontal position unstable`；重启 VINS 并水平静置后消失。若解锁时再现，
  先静置/重启飞控，必要时在 QGC 重新校准加速度计，不要绕过。

## 常见问题

| 现象 | 排查 |
|---|---|
| 桥接一直 `waiting` | VINS 未初始化（`/odometry` 没数据）；README 的 `freq:10` 需要运动激励；VINS 与节点不在同一 `ROS_DOMAIN_ID` |
| `/odometry` 有数据但 PX4 不动 | `EKF2_EV_CTRL=0`；或 `EKF2_HGT_REF` 改了没重启；或 `vision_dry_run: true` |
| 起飞后位置跳变/画圈 | `vision_mount_rpy_deg` 错；`EKF2_EV_DELAY` 不对；VINS 与 PX4 时间戳错位 |
| `vision data stopped` | VINS 断流 > 400 ms（`EV_MAX_INTERVAL=200 ms` 的 2 倍）；PX4 会停止 EV 融合，检查 VINS 进程/CPU |
| `external vision FAULT` | VINS 发散/位置跳变；桥接已停止喂 EV。落地后重启 VINS（管理页 `vins_hardware`）或调用 `/drone/control/vision_reset` |
| 标定后 PX4 位置/高度变成几百米 | 手转过程中 VINS 发散，EKF 跟随。立即重启 VINS；标定工具现在会检查 VIO 位移/跳变并提示结果不可靠 |
| 高度不跟随 | `EKF2_HGT_REF` 必须为 3（室内）；`EKF2_EV_CTRL` 的 bit1（垂直位置）必须置位 |
| 航向缓慢旋转 | 室内用 `EKF2_EV_CTRL=15` 让 VIO 提供航向；室外用 `7` 并确认磁罗盘已校准 |
| `armable=false` | 无 GPS 时 PX4 仍要求有效本地位置/高度；先确认 EV 已在融合（`local_position_ok=true`），并检查 `COM_ARM_WO_GPS=1` |

## 安全边界

- 本桥接只负责把 VIO 送进 EKF2，不接管 Offboard。飞行控制仍走
  `/drone/cmd_vel` / V1 / YOPO。
- VIO 丢失后 PX4 会在约 0.4 s 内停止 EV 融合。室内预设已把
  `COM_OBL_RC_ACT` 设为 `4`（Offboard 丢失 → Land），但“位置精度下降”的具体
  failsafe 由 PX4 1.17 的 `COM_POS_LOW_ACT` / `EV_TSK_*` 决定，**首次试飞前必须
  在台架/系留状态做一次断流测试并确认实际行为**。
- 桥接自带发散保护：VIO 单帧跳变超过 `vision_max_position_jump_m`（默认 2 m）、
  离原点超过 `vision_max_position_m`（默认 30 m）或速度超过
  `vision_max_speed_m_s`（默认 5 m/s）时，立即停止向 PX4 发送 EV 并打印
  `external vision FAULT`。PX4 随后按 EV 超时进入 failsafe。落地后重启 VINS
  或调用 `/drone/control/vision_reset` 才能恢复。
- 飞行中不会重新对齐 VIO；VINS 重启后必须落地，调用
  `ros2 service call /drone/control/vision_reset std_srvs/srv/Trigger {}`，或重启节点。
- `EKF2_EV_POS_*`、`EKF2_EV_DELAY` 和安装旋转都是安全相关参数，改完要重新做台架
  转动检查。
- 实机首次测试请拆桨或系留；不要用未验证的 `vision_mount_rpy_deg` 直接起飞。

### 无 GPS / 无 Home 时的解锁

PX4 在 `COM_ARM_WO_GPS=1` 时**不要求**全局位置和 Home（`systemCheck.cpp` 明确跳过），
但 MAVSDK 的 `health.is_armable` 把 `is_global_position_ok` / `is_home_position_ok`
也算进去了，导致 V1 agent 和 `drone_px4_node` 会先拒绝解锁。

`hardware.yaml` 已为 EV-only 室内配置：

```yaml
arm_require_global_position: false
```

它只忽略 global/home 两项，仍然要求 gyro/accel/mag 校准和有效本地位置；PX4 自己
的 RC/安全开关检查仍然生效。室外以 GPS 为主、需要 RTL/Home 时改回 `true`。

没有 Home 时不要依赖 RTL/返航，失联/失控保护应使用 Land 或 Hold，并在系留/低空
测试中确认。

## 时间戳

ODOMETRY 的 `time_usec` 使用 VINS 消息头（ROS epoch 微秒）。PX4 的
`MavlinkTimesync` 在收敛前直接使用接收时刻，收敛后做时钟偏移补偿；MAVSDK core
自带 TIMESYNC 响应。因此不需要额外的时间同步程序。若发现 `EKF2_EV_DELAY` 无论
怎么调都有固定滞后，可把 `vision_dry_run` 打开，用 `/drone/telemetry/vision` 与
VINS `/odometry` 的同一段运动对比时间戳。
