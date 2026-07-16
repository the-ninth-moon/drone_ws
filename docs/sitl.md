# SITL 环境基线

> 记录于 2026-07-14，阶段 0 验收通过后固化

---

## 版本信息

| 组件 | 版本/Commit |
|---|---|
| PX4-Autopilot | `v1.14.3` commit `1dacb4c` |
| px4_msgs | commit `ffb6e80` |
| Micro-XRCE-DDS Agent | UDP 端口 8888 |
| Gazebo | Garden (gz-sim7) |
| 仿真模型 | `gz_x500` (x500 multirotor) |
| 默认世界 | `default.sdf` |

## 环境配置

- 启动顺序：`./start_sitl.sh` → `./start_ros2_bridge.sh`
- PX4 SITL 默认 HEADLESS（无 Gazebo GUI）
- Agent verbose level: 6 (`-v 6`)
- 端口：UDP 8888 (uXRCE-DDS), UDP 14550 (MAVLink QGC)
- DDS client 通过 `dds_topics.yaml` 配置，已包含所有 10 个必需 topic

## `/fmu/out/*` Topic 清单

| Topic | px4_msgs 类型 | 发布频率 | QoS |
|---|---|---|---|
| `/fmu/out/battery_status` | `BatteryStatus` | ~5 Hz | BestEffort + TransientLocal |
| `/fmu/out/failsafe_flags` | `FailsafeFlags` | ~10 Hz | BestEffort + TransientLocal |
| `/fmu/out/sensor_combined` | `SensorCombined` | ~250 Hz | BestEffort + TransientLocal |
| `/fmu/out/timesync_status` | `TimesyncStatus` | ~1 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_attitude` | `VehicleAttitude` | ~250 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` | 事件驱动 | BestEffort + TransientLocal |
| `/fmu/out/vehicle_control_mode` | `VehicleControlMode` | ~10 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_global_position` | `VehicleGlobalPosition` | ~50 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_gps_position` | `SensorGps` | ~5 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_land_detected` | `VehicleLandDetected` | ~10 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | ~50 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_odometry` | `VehicleOdometry` | ~50 Hz | BestEffort + TransientLocal |
| `/fmu/out/vehicle_status` | `VehicleStatus` | ~5 Hz | BestEffort + TransientLocal |

已配置但不定期发布的 topic（事件/任务驱动）：`collision_constraints`, `position_setpoint_triplet`, `vehicle_trajectory_waypoint_desired`

## `/fmu/in/*` Topic 清单

| Topic | px4_msgs 类型 | QoS |
|---|---|---|
| `/fmu/in/offboard_control_mode` | `OffboardControlMode` | BestEffort + Volatile |
| `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | BestEffort + Volatile |
| `/fmu/in/vehicle_command` | `VehicleCommand` | BestEffort + Volatile |
| `/fmu/in/vehicle_attitude_setpoint` | `VehicleAttitudeSetpoint` | BestEffort + Volatile |
| *(及 9 个其他订阅 topic)* | | BestEffort + Volatile |

## SITL 仿真基线

- 默认位置：47.397743, 8.545594 (苏黎世)
- GPS fix type: 3 (3D fix)
- 初始高度：~488 m (AMSL)
- 电池：仿真 4S LiPo，16.2V，剩余 100%
- 姿态初始值：q = [0.707, -0.0004, 0.00001, 0.707] (水平)
- 起飞前 `landed: true`, `armed: false`, `nav_state: MANUAL`

## dds_topics.yaml 变更记录

2026-07-14：新增 3 个 topic（开发指南阶段 0 要求）
- `battery_status`（电池状态）
- `vehicle_land_detected`（落地检测）
- `vehicle_command_ack`（命令确认）

文件位置：`PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml`

## 注意事项

1. `vehicle_command_ack` 是事件驱动 topic，须发送命令后才在 DDS 中可见
2. 所有 `/fmu/out/*` QoS 为 `BestEffort + TransientLocal`，不是 ROS 2 默认的 `Reliable`
3. 订阅时必须显式指定兼容 QoS，否则无法收到数据
4. 仿真时间：`use_sim_time=true` 时 PX4 使用 lockstep scheduler
