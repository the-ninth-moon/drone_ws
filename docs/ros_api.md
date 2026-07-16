# ROS 2 公共 API 文档

> 最后更新：2026-07-14 — 阶段 2 完成

---

## 命名空间

所有对外接口使用 `/drone` 命名空间。`/drone/internal` 仅限本项目内部节点使用，不承诺对第三方稳定。

---

## 内部遥测 Topic（`/drone/internal/fcu/*`）

这些 topic 由 `drone_px4_gateway` 发布，供 `drone_telemetry` 和 `drone_control` 使用。

### `/drone/internal/fcu/imu`

| 属性 | 值 |
|---|---|
| 类型 | `sensor_msgs/msg/Imu` |
| QoS | Reliable + TransientLocal (内部可靠传输) |
| 频率 | ~250 Hz |
| 坐标系 | 角速度和线加速度：FLU 机体；姿态：FLU→ENU |
| frame_id | `base_link` |

来源：PX4 `sensor_combined` + `vehicle_attitude`

### `/drone/internal/fcu/gps_fix`

| 属性 | 值 |
|---|---|
| 类型 | `sensor_msgs/msg/NavSatFix` |
| QoS | SensorDataQoS |
| 频率 | ~5 Hz |
| 坐标系 | WGS84 经纬度 + AMSL 高度 |
| frame_id | `gps_link` |

来源：PX4 `sensor_gps`（原始 GPS 未经 EKF 融合）

### `/drone/internal/fcu/local_odometry`

| 属性 | 值 |
|---|---|
| 类型 | `nav_msgs/msg/Odometry` |
| QoS | SensorDataQoS |
| 频率 | ~50 Hz（每次 local_position 更新触发） |
| 坐标系 | ENU 世界，位置/速度从 NED 转换 |
| frame_id | `odom` → `base_link` |

来源：PX4 `vehicle_local_position` + `vehicle_attitude`

### `/drone/internal/fcu/battery`

| 属性 | 值 |
|---|---|
| 类型 | `sensor_msgs/msg/BatteryState` |
| QoS | SensorDataQoS |
| 频率 | ~5 Hz |
| frame_id | `""` |

来源：PX4 `battery_status`

### `/drone/internal/fcu/vehicle_state`

| 属性 | 值 |
|---|---|
| 类型 | `drone_interfaces/msg/VehicleState` |
| QoS | Reliable + TransientLocal, depth=1 |
| 频率 | 10 Hz |
| frame_id | `""` |

聚合字段：
- `connected` — PX4 连接状态（ConnectionMonitor 通过 per-topic 新鲜度判定）
- `armed` / `offboard` / `failsafe` — PX4 直接状态
- `flight_mode` — 人类可读字符串（MANUAL, OFFBOARD, AUTO_TAKEOFF 等）
- `landed_state` — 从 VehicleLandDetected 推导
- `position_valid` / `velocity_valid` / `gps_valid` — 数据有效性标志

---

## 坐标系约定

遵循 REP-103：

| 坐标系 | 用途 | 方向 |
|---|---|---|
| ENU 世界 | 位置、线速度参考 | X=东, Y=北, Z=上 |
| FLU 机体 | IMU、角速度参考 | X=前, Y=左, Z=上 |

转换发生在 `drone_px4_gateway` 内部（`CoordinateConverter`）：
- NED → ENU：`(x_north, y_east, z_down) → (y_east, x_north, -z_up)_enu`
- FRD → FLU：`(x_forward, y_right, z_down) → (x_forward, -y_left, -z_up)_flu`
- PX4 Quaternion (FRD→NED) → ROS Quaternion (FLU→ENU)：两步 quaternion swizzle

---

## 公共遥测 Topic（`/drone/telemetry/*`）

由 `drone_telemetry` 发布（已实现），经过数据校验和缓存后从内部 topic 转发。

| 公共 Topic | 类型 | QoS | frame_id |
|---|---|---|---|
| `/drone/telemetry/imu` | `sensor_msgs/Imu` | Reliable+TransientLocal | `base_link` |
| `/drone/telemetry/gps/fix` | `sensor_msgs/NavSatFix` | Reliable+TransientLocal | `gps_link` |
| `/drone/telemetry/local_odometry` | `nav_msgs/Odometry` | Reliable+TransientLocal | `odom`→`base_link` |
| `/drone/telemetry/battery` | `sensor_msgs/BatteryState` | Reliable+TransientLocal | — |
| `/drone/telemetry/vehicle_state` | `drone_interfaces/VehicleState` | Reliable+TransientLocal | — |

### 诊断 Topic

| Topic | 类型 | QoS | 频率 |
|---|---|---|---|
| `/drone/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Reliable | 1 Hz |

诊断条目：`px4_connection`、`imu_freshness`、`gps_freshness`、`odometry_freshness`、`battery_health`、`vehicle_status_freshness`

## 控制接口（`/drone/control/*`）

由 `drone_control` 提供（已实现）。

### 控制服务

| Service | 类型 | 说明 |
|---|---|---|
| `/drone/control/acquire_control` | `AcquireControl` | 获取控制租约 |
| `/drone/control/release_control` | `ReleaseControl` | 释放控制租约 |
| `/drone/control/arm` | `Arm` | 解锁/上锁（需租约） |
| `/drone/control/set_flight_mode` | `SetFlightMode` | 语义模式切换（HOLD/MANUAL/EXTERNAL_CONTROL） |
| `/drone/control/return_to_launch` | `ReturnToLaunch` | 返航（需租约） |

### 速度控制 Topic

| Topic | 类型 | QoS | 说明 |
|---|---|---|---|
| `/drone/control/velocity_command` | `VelocityCommand` | BestEffort, depth=1 | 公共速度输入（ENU/FLU） |
| `/drone/control/status` | `ControlStatus` | Reliable+TransientLocal, depth=1 | 当前控制状态 |

### 速度指令规则

- `frame_id` 仅允许 `odom`（ENU 世界）或 `base_link`（FLU 机体）
- `valid_for` 默认 250ms，最大 500ms
- `sequence` 每租约单调递增
- 速度限幅：水平 2m/s、上升 1m/s、下降 0.7m/s、偏航 0.8rad/s（初始安全参数）
- TTL 过期或输入中断 → 零速制动 → HOLD

## 未来接口（阶段 6+ 实现）

### Actions

- `/drone/control/takeoff` → `Takeoff.action`
- `/drone/control/land` → `Land.action`

---

## QoS 策略

| 数据类型 | 推荐 QoS | 原因 |
|---|---|---|
| IMU/GPS/Odom/Battery | SensorDataQoS (BestEffort) | 高频、允许丢帧、不堆积旧数据 |
| VehicleState/ControlStatus | Reliable + TransientLocal, depth 1 | 状态变更必须可靠送达 |
| VelocityCommand | KeepLast(1), BestEffort | 频率高、安全依赖 TTL 和 watchdog |
| Diagnostics | Reliable | 诊断不可丢失 |
| Services/Actions | 默认 Reliable | 请求-应答模式要求可靠传输 |

**注意**：PX4 DDS 输出为 BestEffort + TransientLocal。订阅 PX4 topic 时必须使用兼容 QoS，ROS 2 默认 Reliable 将无法收到数据。
