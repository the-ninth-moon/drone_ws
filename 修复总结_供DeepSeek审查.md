# PX4 ROS2 仿真起飞问题修复总结

> 整理日期：2026-07-16  
> 用途：供 DeepSeek 或后续开发者复核本轮修改  
> 测试范围：PX4 v1.14.3、ROS2 Humble、uXRCE-DDS、Gazebo `gz_x500` SITL  
> 注意：本轮只测试了仿真，没有连接或操作实机。

## 1. 背景与目标

项目使用 PX4 原生 uXRCE-DDS 与 ROS2 通信，不使用 MAVROS。系统划分为 PX4 网关、遥测、控制、安全仲裁、CLI 等模块。

本轮工作的直接原因是：按照《使用说明》启动仿真后，Gazebo 中的无人机无法正常起飞。目标是定位并修复飞行链路，同时主动执行一次完整的 SITL 起飞、悬停、降落测试。

## 2. 定位到的主要根因

### 2.1 PX4 输入话题 QoS 不兼容

`/fmu/in/vehicle_command`、`/fmu/in/offboard_control_mode` 和 `/fmu/in/trajectory_setpoint` 原先使用 `BestEffort + Volatile`。

运行时 ROS2 明确报告 Durability QoS 不兼容，并提示不会发送消息。因此解锁、模式切换、起飞和 Offboard 设定点可能根本没有送达 PX4。

修复为：

- `BestEffort`
- `TransientLocal`

### 2.2 Offboard 状态机没有真正进入工作流程

原先 `OffboardSession::start_presend()`、`enter_offboard()` 等流程没有被完整调用，速度指令在 Session 为 `IDLE` 时会被忽略。

修复后流程为：

1. 收到 `EXTERNAL_CONTROL` 模式请求。
2. 开始以 20 Hz 预发送零速度 Offboard 设定点。
3. 满足预发送时间后发送 PX4 Offboard 模式请求。
4. 只有在 `VehicleStatus` 确认 PX4 已进入 Offboard 后，Session 才进入 `ACTIVE`。
5. 离开 Offboard 时先发送零速度刹车，再切换 HOLD。

### 2.3 PX4 自定义模式参数错误

原代码错误地把 `VehicleStatus::NAVIGATION_STATE_*` 当作 `VEHICLE_CMD_DO_SET_MODE` 的 `param2`。

根据 PX4 v1.14 本地源码，改为 MAVLink/PX4 custom mode：

- MANUAL：main mode `1`
- HOLD：main mode `4`，AUTO sub mode `3`
- OFFBOARD：main mode `6`

### 2.4 PX4 输入消息时间戳使用了错误时钟

原代码使用 ROS `node.now()` 生成 PX4 输入消息时间戳。在 SITL 中，ROS `/clock` 与 PX4 启动时间可能属于不同 epoch，曾观察到约 `1.78e15 us` 与数十亿微秒之间的明显差异和时间回退告警。

修复后：

- 从最新 `/fmu/out/vehicle_status` 和 `/fmu/out/vehicle_local_position` 获取 PX4 时间戳。
- `VehicleCommand`、`OffboardControlMode`、`TrajectorySetpoint` 使用 PX4 时间基准。
- Offboard 预发送和刹车持续时间使用单调时钟，不依赖仿真时钟 epoch。

### 2.5 起飞命令把经纬度 `(0,0)` 错当作“当前位置”

原代码向 `VEHICLE_CMD_NAV_TAKEOFF` 的 `param5`、`param6` 发送 `0.0`，注释认为这表示使用当前位置。

检查 PX4 Navigator 源码后确认：只要经纬度是有限数值，PX4 就会把它当成真实目标坐标。因此 `(0,0)` 是真实的赤道/本初子午线坐标，不是当前位置。

修复为：

- `param5 = NaN`
- `param6 = NaN`

PX4 收到非有限经纬度后才会回退到当前经纬度。

### 2.6 起飞高度语义不一致

CLI 的 `--altitude 3` 表示相对当前地面高度 3 米，但 PX4 `VEHICLE_CMD_NAV_TAKEOFF.param7` 使用 AMSL 高度。

修复为：

```text
PX4目标高度AMSL = 当前VehicleGlobalPosition.alt + 用户请求的相对高度
```

没有有效全球位置时，网关会拒绝起飞命令。

### 2.7 动作完成容差与 PX4 不一致

PX4 v1.14 默认 `NAV_MC_ALT_RAD=0.8m`。自动起飞进入该接受半径后可以转入悬停，但动作服务器原先要求误差不超过 `0.3m` 并继续稳定 2 秒，导致 PX4 已认为起飞完成，而 ROS2 Action 最终超时。

修复后新增参数：

- `takeoff.altitude_tolerance_m`，默认 `0.9m`
- `takeoff.stabilize_time_s`，默认 `0.0s`

默认容差与 PX4 的接受半径匹配。若修改 PX4 的 `NAV_MC_ALT_RAD`，应同步修改 ROS2 参数。

### 2.8 解锁服务只表示“命令已发送”

原 CLI 收到网关返回后直接打印解锁成功，但此时 PX4 可能尚未解锁或已经拒绝命令。

修复后 CLI 会订阅 `VehicleState`，等待最多 5 秒，只有收到 `armed=true` 才输出：

```text
success: True
reason: Armed confirmed by PX4
```

未确认时会明确报告 `Arm command was not confirmed by PX4`。

### 2.9 控制状态机可能永久卡在 ARMING

PX4 可能在两次 ROS2 状态采样之间完成“解锁后自动上锁”。原状态机只依赖 armed 上升/下降沿，可能错过短暂的 armed 状态并永久停在 `ARMING`。

修复后每次收到 PX4 遥测都会进行权威状态校准：

- `STANDBY/ARMING + armed=true` → `ARMED`
- 任何主要飞行状态收到 `armed=false` → `STANDBY`
- `STANDBY` 允许由外部解锁遥测直接进入 `ARMED`

### 2.10 安全和易用性修复

- 公共 Arm 服务不再允许客户端请求 `force=true`。
- PX4 强制解锁 magic number 修正为 `21196`，但公共接口仍禁止使用。
- Takeoff/Land Action 在发送命令前执行安全检查。
- Action 超时使用 `abort`，不再错误地报告 `succeed`。
- 起飞超时但飞机已在空中时，控制状态保留为可降落的 `FLYING`。
- Arm/Disarm 改为幂等操作：已解锁再次解锁、已上锁再次上锁都返回成功。
- 当时的 CLI 租约抢占行为已被后续架构简化完全移除（见第 10 节）。
- 遥测和控制节点与网关统一使用 `use_sim_time:=true`。

## 3. 主要修改文件

### PX4 网关

- `src/drone_px4_gateway/src/vehicle_command_sender.cpp`
- `src/drone_px4_gateway/include/drone_px4_gateway/vehicle_command_sender.hpp`
- `src/drone_px4_gateway/src/offboard_session.cpp`
- `src/drone_px4_gateway/include/drone_px4_gateway/offboard_session.hpp`
- `src/drone_px4_gateway/src/px4_gateway_node.cpp`
- `src/drone_px4_gateway/include/drone_px4_gateway/command_ack_tracker.hpp`

### 控制与安全

- `src/drone_control/src/control_node.cpp`
- `src/drone_control/src/flight_state_machine.cpp`
- `src/drone_control/src/takeoff_action_server.cpp`
- `src/drone_control/src/land_action_server.cpp`
- `src/drone_control/include/drone_control/takeoff_action_server.hpp`
- `src/drone_control/include/drone_control/land_action_server.hpp`

### CLI 与启动脚本

- `src/drone_cli/drone_cli/commands.py`
- `src/drone_cli/drone_cli/lease_manager.py`（后续架构简化时已删除）
- `start_drone.sh`
- `使用说明.md`

## 4. 实际 SITL 测试过程和结果

测试使用干净重启的 PX4/Gazebo 实例。旧实例曾收到错误的 `(0,0)` 起飞命令，产生位置漂移和 EKF 重置，因此最终验收前完整重启了 PX4、Gazebo 和 MicroXRCEAgent。

### 4.1 起飞前状态

```text
Connected:   True
Flight Mode: AUTO_LOITER
Armed:       False
Landed:      ON_GROUND
Failsafe:    False
GPS Valid:   True
Pos Valid:   True
Sys Status:  STANDBY
Control:     STANDBY
```

### 4.2 解锁

```text
success: True
reason: Armed confirmed by PX4
```

### 4.3 起飞

执行：

```bash
drone takeoff --altitude 3 --timeout 45
```

高度反馈从约 `0.2m` 持续上升至 `2.06m` 后进入 PX4 的 `0.8m` 高度接受范围，Action 正常完成：

```text
success: True
reason: Takeoff complete
```

起飞后状态：

```text
Flight Mode: AUTO_LOITER
Armed:       True
Landed:      IN_AIR
Control:     FLYING
```

### 4.4 降落

执行：

```bash
drone land --timeout 60
```

高度从约 `2.4m` 连续下降到接近地面，结果：

```text
success: True
reason: Landing confirmed by PX4 land detector
```

最终状态：

```text
Connected:   True
Armed:       False
Landed:      ON_GROUND
Sys Status:  STANDBY
Control:     STANDBY
```

测试结束后已停止工作区节点、PX4 SITL、Gazebo 和 MicroXRCEAgent，没有保留后台测试进程。

## 5. 单元测试结果

使用可写的临时 ROS 日志目录执行功能单测：

```text
drone_px4_gateway:
  test_coordinate_converter   PASS
  test_timestamp_converter    PASS
  2/2 passed

drone_control:
  test_flight_state_machine   PASS
  test_velocity_controller    PASS
  test_safety_guard           PASS
  4/4 passed
```

网关和控制节点重新构建、安装成功；`drone_cli` 也重新执行了 `colcon build --symlink-install`。

## 6. 测试时使用的临时 PX4 参数

PX4 默认：

```text
COM_DISARM_PRFLT = 10s
```

这意味着解锁后 10 秒没有起飞，PX4 会自动上锁。自动化工具的权限确认和命令启动可能超过 10 秒，因此最终 SITL 测试中仅对该次仿真实例临时执行：

```text
param set COM_DISARM_PRFLT 60
```

该设置仅用于 SITL 测试，没有写入本项目代码，也不建议为了方便应用到实机。《使用说明》中已经加入相关提示。

## 7. 已知剩余问题与建议审查项

### 7.1 CommandAckTracker 尚未形成完整闭环

网关已经接收 `VehicleCommandAck`，也存在 `CommandAckTracker`，但多数内部 FCU 服务仍以“消息已发布”作为同步返回条件，没有逐条等待并解释 PX4 ACK。

本轮通过 PX4 遥测确认解决了解锁误报，起飞/降落 Action 也通过状态闭环判断，但建议后续实现：

- 命令注册、ACK 匹配和超时。
- 区分 ACCEPTED、TEMPORARILY_REJECTED、DENIED、FAILED、UNSUPPORTED。
- 避免同 command ID 并发请求时发生错误匹配。

### 7.2 完整 `colcon test` 尚未全绿

功能 GTest 已通过，但仓库原有的质量检查仍有大量失败：

- `ament_copyright`：许多文件没有版权头。
- `ament_cpplint`：版权、include 顺序等问题。
- `ament_uncrustify`：存量格式不符合 ROS2 风格。

这些失败大多是已有的全仓库格式债务，不是本轮飞行功能回归。建议单独安排一次机械化格式和版权头整理，并避免与功能修改混在同一提交。

### 7.3 状态字段已补齐

`ControlStatus.velocity_input_fresh` 现在由 `VelocityController` 的实际 TTL 新鲜度计算；watchdog 因输入超时下发零速度后，`velocity_watchdog_active` 会置为 `true`，收到下一条有效速度指令后清除。

### 7.4 速度和 Offboard 尚未完成本轮实飞验收

本轮验证重点是自动解锁、起飞和降落。虽然已修复 Offboard QoS、时间戳、预发送和模式确认链路，但没有在最终干净实例上完成一轮带水平位移的速度指令验收。

建议下一轮测试：

1. 起飞并确认 `FLYING`。
2. 请求 `EXTERNAL_CONTROL`。
3. 确认 PX4 `nav_state=OFFBOARD`。
4. 发送低速、短时间速度命令。
5. 检查 ENU→NED 方向、看门狗归零和 HOLD 退出。
6. 降落并核对最终位置。

### 7.5 PX4 时间同步仍值得继续观察

测试中曾观察到 MicroXRCE 时间同步重置和 PX4 输出时间戳回退。当前输入消息使用最新 PX4 输出时间基准，可避免 ROS epoch 直接污染输入，但建议后续：

- 明确 PX4 DDS 时间戳在时间同步前后的语义。
- 为时间回退添加专项测试。
- 避免把正常的 uXRCE 时间同步重置误判为 PX4 整机重启。

## 8. 给 DeepSeek 的复核重点

建议优先检查以下内容：

1. `VehicleCommand`、`OffboardControlMode`、`TrajectorySetpoint` 的 QoS 是否与 PX4 v1.14 uXRCE-DDS 完全匹配。
2. 使用最新 PX4 输出时间戳生成输入时间戳是否存在竞态，是否应抽象成独立 PX4 时间源。
3. `VEHICLE_CMD_NAV_TAKEOFF` 的 AMSL 高度和 `NaN` 经纬度处理是否覆盖实机 GPS/EKF 重置场景。
4. Takeoff Action 默认 `0.9m` 容差是否应从配置文件显式绑定 PX4 的 `NAV_MC_ALT_RAD`。
5. 状态机遥测校准是否存在意外把暂态飞行状态降级为 `STANDBY` 的边界情况。
6. 如何以 ROS2 callback group 和多线程执行器安全地补齐 CommandAckTracker，而不在服务回调中造成死锁。
7. Offboard 速度控制是否需要增加 mutex，以及输入新鲜度状态是否应区分“从未收到输入”和“输入超时后已制动”。

## 9. 当前结论

原先“Gazebo 无人机无法起飞”的主要链路问题已经修复，干净 SITL 实例已实际完成：

```text
连接 → 解锁确认 → 自动起飞 → 悬停 → 自动降落 → 地面上锁
```

当前可以继续进入下一阶段：重点验证 Offboard 速度控制、完善 ACK 闭环、补齐状态字段，并集中处理全仓库 lint/格式债务。

---

## 10. 2026-07-16 架构简化（当前有效）

本机 CLI、YOPO 和其他机载算法均运行在同一可信控制域。此前为它们设计的通用控制租约、优先级抢占和 `lease_id`/`sequence` 字段造成了不必要的协议复杂度，现已移除。

- 删除 `AcquireControl` / `ReleaseControl` 服务、`CommandArbiter`、`ControlLease`、CLI 的 `LeaseManager` 以及对应测试。
- `Arm`、`SetFlightMode`、`ReturnToLaunch`、`Takeoff`、`Land` 和 `VelocityCommand` 不再包含 `lease_id`；`VelocityCommand` 也不再包含 sequence。
- 本机命令仍统一经过 `SafetyGuard`、飞行状态机、速度 TTL、限幅与 watchdog；这部分安全边界没有放宽。
- 未来上位机只通过默认关闭的网络模块接入。网络模块负责认证、授权、deadline、限流和断链处理，然后转发已接受的离散命令；首版不向网络客户端开放连续速度控制。

这是一个有意的 ROS 2 接口破坏性变更：旧的租约客户端需要按当前接口重新构建。需要重新执行构建与单元测试，并在下一轮 SITL 中复验自动起降和速度 watchdog。

---

## 11. 2026-07-16 SITL 复验后的 watchdog 修复

本轮 SITL 已完成解锁、起飞、进入 Offboard、速度前移、偏航、HOLD 制动和 PX4 落地检测确认的自动降落。复验发现控制节点在 `use_sim_time:=true` 且无 `/clock` 时，`now()` 恒为零：`ControlStatus` 时间戳为零，速度 watchdog 也无法自然过期。

修复如下：

- `VelocityController` 的 TTL/watchdog 基准改为控制节点收到命令时的本机单调时钟，不再依赖 header 时间或 ROS 仿真时钟。
- 非正 `valid_for` 明确拒绝；到期后 watchdog 可靠发布零速度并记录活动状态。
- 当 ROS 时间为零时，`ControlStatus.header.stamp` 回退到系统时间，避免发布无效全零时间戳。
- `tools/drone_control.py` 增加 Offboard 状态门：起飞后必须按 `O` 并等待确认才能发送运动命令；`H`/空格发送零速度并切回 HOLD，降落前也会先退出 Offboard。

仍需在下一次 SITL 中专门验证“停止速度发布后 watchdog 自动零速”的端到端行为；此前该行为因时钟缺陷无法成立。
