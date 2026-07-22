# PX4 机载电脑网络桥接端开发要求

## 1. 文档目的

本文定义 PX4 机载电脑端与 Android 控制 App 对接所需的网络桥接程序。该程序负责将手机 UDP 协议转换为当前 `drone_ws` 已定义的 ROS 2 `/drone/*` 接口。

网络通信必须遵守 [手机—机载电脑 UDP 协议 v1](PHONE_DRONE_UDP_PROTOCOL_V1.md)。

## 2. 现有 PX4 软件边界

当前 `raw_material/drone_ws` 已形成以下边界：

```text
PX4 SITL / PX4 实机
        │ MAVLink UDP / Serial
        ▼
drone_px4_node（MAVSDK + ROS 2）
        │
        ├── /drone/telemetry/*
        ├── /drone/state
        ├── /drone/cmd_vel
        └── /drone/control/*
```

必须保留的架构原则：

- `drone_px4_node` 是唯一直接连接 MAVSDK/MAVLink 的程序。
- 手机网络桥接程序不得直接使用 MAVSDK 或 MAVLink。
- 手机网络桥接程序只调用 `/drone/*` ROS 2 接口。
- SITL 与实机只改变配置，不复制网络和控制逻辑。
- 当前 Flask `drone_web` 可以继续用于本机调试，但不得成为 Android 的依赖。

## 3. 推荐 ROS 2 包

在 `drone_ws` 中新增独立 Python 包：

```text
src/drone_phone_bridge/
├── drone_phone_bridge/
│   ├── node.py
│   ├── udp_transport.py
│   ├── protocol.py
│   ├── command_executor.py
│   ├── telemetry_aggregator.py
│   ├── control_lease.py
│   └── config.py
├── resource/
├── test/
├── package.xml
├── setup.cfg
└── setup.py
```

职责分离：

- `udp_transport`：Socket 生命周期、接收和发送。
- `protocol`：v1 消息解析、校验和编码。
- `command_executor`：ROS 2 服务调用、去重和结果缓存。
- `telemetry_aggregator`：ROS 话题快照和限频上报。
- `control_lease`：单控制端会话和超时释放。
- `node`：组合上述组件，不堆积业务实现。

## 4. ROS 2 接口要求

### 4.1 订阅

```text
/drone/state                         drone_interfaces/msg/VehicleState
/drone/telemetry/odometry            nav_msgs/msg/Odometry
/drone/telemetry/imu                 sensor_msgs/msg/Imu
/drone/telemetry/gps/fix             sensor_msgs/msg/NavSatFix
/drone/telemetry/battery             sensor_msgs/msg/BatteryState
```

### 4.2 发布

```text
/drone/cmd_vel                       geometry_msgs/msg/TwistStamped
```

### 4.3 服务客户端

```text
/drone/control/arm                   std_srvs/srv/SetBool
/drone/control/takeoff               drone_interfaces/srv/Takeoff
/drone/control/land                  std_srvs/srv/Trigger
/drone/control/offboard              std_srvs/srv/SetBool
```

网络接收线程不得同步阻塞等待 ROS 服务。动作必须提交到独立执行队列，完成后异步返回 `command_result`。

## 5. 配置要求

建议配置文件：

```yaml
drone_phone_bridge:
  ros__parameters:
    drone_id: "px4-drone-01"
    phone_host: "192.168.43.1"
    phone_port: 8081
    local_port: 0
    hello_interval_s: 1.0
    phone_heartbeat_timeout_s: 3.0
    velocity_timeout_s: 0.3
    telemetry_rate_hz: 10.0
    state_rate_hz: 5.0
    battery_rate_hz: 1.0
    max_forward_m_s: 3.0
    max_right_m_s: 3.0
    max_up_m_s: 1.0
    max_yaw_rate_rad_s: 1.5
    ssh_port: 22
```

要求：

- 手机 IP 不得硬编码在源代码中。
- SITL 和实机使用不同 YAML 文件。
- `drone_id` 在同一机群中必须唯一，重启后保持不变。
- 每次桥接进程启动生成新的随机 session UUID。
- 所有安全限值必须能通过参数降低，但不能由单个 UDP 数据报临时提高。

## 6. 网络生命周期

### 6.1 启动

1. 初始化 ROS 2 节点和订阅/服务客户端。
2. 创建 UDP Socket，可选择系统分配本地端口。
3. 生成本次进程 session UUID。
4. 立即向配置的手机地址发送 `hello`。
5. 手机尚未响应时每秒重发 `hello`。
6. 网络错误后继续重试，不要求重启 ROS 2 节点。

### 6.2 连接维持

- 收到手机有效心跳后更新最后在线时间。
- 超过 3 秒没有手机心跳时发布零速度、清空速度缓存、释放控制权，并继续发送 `hello` 等待恢复。
- 手机地址由配置给出；收到有效协议消息后使用其实际来源地址回复，同时验证来源会话和目标 `drone_id`。

### 6.3 退出

- 停止接收新动作。
- 发布零速度并释放控制权。
- 停止定时器和后台线程。
- 关闭 UDP Socket。
- 不在 ROS 已 shutdown 后继续创建服务请求或发布消息。

## 7. 注册与能力报告

`hello` 至少报告：

- `drone_id`
- `vehicle="PX4"`
- hostname
- SSH 端口
- 支持的动作能力
- 是否支持 `velocity_body`

第一版 capabilities：

```text
arm
disarm
takeoff
land
offboard
velocity_body
```

如果某项 ROS 服务不可用，不得仍然宣称对应能力可用。

## 8. 控制权管理

同一时刻只接受一个 Android session 控制：

- `control_acquire` 成功后记录 Android session ID。
- 已被其他有效会话持有时拒绝新的取得请求。
- 当前会话持续心跳时维持控制权。
- `control_release`、心跳超时或桥接重启时释放。
- 控制权切换前发布零速度。
- 不持有控制权的会话只能查看遥测，不能执行动作或发送速度。

后续如果需要 ROS 2 本地自主程序与手机共同控制，应另行设计控制仲裁器，不能在本桥接程序中采用“最后一条消息获胜”。

## 9. 离散动作执行

处理流程：

```text
收到 action
  → 校验协议版本和目标 drone_id
  → 校验来源控制权
  → 校验动作名称和参数
  → 回复 command_ack
  → 检查是否已处理
  → 提交 ROS 2 服务调用
  → 返回 command_result
  → 缓存结果用于重复请求
```

### 9.1 去重

- 去重键为请求的 `session_id + sequence`。
- 重复请求不得再次调用 ROS 服务。
- 对正在执行的重复请求重新发送 ACK。
- 对已完成的重复请求重新发送缓存的结果。
- 缓存必须有数量或时间上限，禁止无限增长。

### 9.2 状态和参数检查

- PX4 未连接时拒绝飞行动作。
- 不持有控制权时拒绝飞行动作。
- 起飞高度限制在安全配置范围内，例如 `0.5..20m`。
- 已在空中时拒绝重复起飞。
- 未满足状态条件时拒绝进入 Offboard。
- 降落前清空速度命令。
- 上锁前确认不在空中，除非未来明确加入紧急操作协议。

### 9.3 结果语义

- `command_ack`：网络桥接程序已接收。
- `command_result.success=true`：ROS 2 服务返回接受/成功。
- ROS 2 服务超时、拒绝或抛出异常时返回失败和可读原因。
- 不得把 ACK 当作飞行成功。

## 10. 连续速度控制

### 10.1 输入验证

- 只接受当前控制会话的 `velocity_body`。
- 数值必须是有限浮点数。
- 丢弃重复和乱序序号。
- 对每个轴执行机载端最终限幅。
- 不允许手机通过消息提高机载配置的最大限值。

### 10.2 坐标转换

手机协议使用前、右、上、顺时针为正；ROS 2 `/drone/cmd_vel` 使用 FLU，即前、左、上、逆时针为正。

```text
TwistStamped.header.frame_id = "base_link"
Twist.linear.x  = forward_m_s
Twist.linear.y  = -right_m_s
Twist.linear.z  = up_m_s
Twist.angular.z = -yaw_clockwise_rad_s
```

### 10.3 Watchdog

- 每次有效速度消息更新时间戳。
- 300ms 未收到新速度后发布零速度。
- 手机心跳超时后发布零速度并释放控制权。
- 收到 `land`、`offboard_stop` 或 `control_release` 时立即归零。
- ROS 2 发布异常不得让旧速度继续保持为有效状态。

现有 `drone_px4_node` 的 `CommandStore` 和 `OffboardStream` 已具有约 300ms 超时归零，应保留。桥接层是第一层保护，`drone_px4_node` 是第二层保护。

## 11. 状态和遥测上报

### 11.1 `vehicle_state`

从 `/drone/state` 映射，建议 5Hz：connected、armed、in_air、landed、offboard、failsafe、flight_mode、status 和 relative_altitude_m。

### 11.2 `telemetry`

从 odometry、GPS 和必要的 IMU 数据聚合，建议 10Hz：

- GPS 纬度、经度和绝对高度。
- ENU 位置和速度。
- 后续需要时再加入姿态，不为第一版塞入超大 JSON。

### 11.3 `battery`

从 `/drone/telemetry/battery` 映射，建议 1Hz：voltage_v、current_a 和 remaining_percent。

### 11.4 上报规则

- 每类消息独立限频。
- 没有有效数据时省略对应字段，不使用虚构值。
- 单个数据报保持在 1200 字节以内。
- ROS 回调只更新线程安全快照，UDP 定时器读取快照发送。
- 手机暂时离线时允许降低遥测频率。

## 12. SSH 和设备发现

- 为机载电脑配置稳定 hostname，例如 `px4-drone-01`。
- 启用 SSH 服务并确认监听端口。
- 建议安装并启用 Avahi/mDNS。
- 广播 `_ssh._tcp` 服务。
- `hello` 同时报告 hostname 和 SSH 端口。

Android 可以同时通过协议注册、mDNS 和 TCP `22` 扫描识别机载电脑。

## 13. 启动和部署

- 将 bridge 加入 `drone_bringup` launch 文件。
- `sitl.yaml` 和 `hardware.yaml` 分别配置手机地址和安全限值。
- 提供独立启动脚本或 systemd 服务。
- systemd 设置合理的自动重启策略。
- 启动日志打印 `drone_id`、本次 session ID、手机目标地址、ROS 接口状态和安全限值。
- 不得在日志中打印未来加入的预共享密钥。

## 14. 安全要求

- 真机测试前必须先完成 SITL 验收。
- 未认证的开发版本只允许在私有热点或可信局域网使用。
- 生产版本应加入预共享密钥和消息认证。
- 机载端是所有速度和高度限制的最终执行点。
- 畸形或恶意 UDP 包不能阻塞 ROS executor。
- 命令队列、结果缓存和日志必须有界。
- 降落流程不能被过期速度命令覆盖。
- 网络断开负责速度归零和释放控制权；PX4 的 RC loss/offboard loss 行为由 PX4 参数另行配置和验证。

## 15. 测试计划

### 15.1 协议单元测试

- 共享合法 JSON 报文。
- 缺字段、类型错误、未知版本和超长数据报。
- 重复动作和结果缓存。
- 重复、乱序速度。
- NaN、Infinity 和越界数值。
- 非当前控制会话的命令。

### 15.2 假 ROS 接口测试

- 验证 UDP action 到 ROS 服务的映射。
- 验证 ROS 服务结果到 `command_result`。
- 验证 ROS 话题到遥测 JSON。
- 模拟服务超时、拒绝和异常。

### 15.3 假手机测试

提供命令行 UDP 测试工具，支持响应 `hello` 和心跳、请求控制权、发送动作和 20Hz 速度，并能注入丢包、重复、乱序、延迟和心跳中断。

### 15.4 PX4 SITL 测试

```text
手机注册
  → PX4 connected
  → 取得控制权
  → 解锁
  → 起飞
  → 进入 Offboard
  → 前后左右/升降/旋转
  → 松杆归零
  → 心跳中断归零
  → 恢复连接
  → 降落
  → 上锁
```

同时观察 Android 状态、bridge 日志、`/drone/state`、`/drone/cmd_vel`、PX4/Gazebo 实际运动和 `drone_px4_node` watchdog 日志。

### 15.5 真机测试顺序

1. 拆桨验证网络、SSH、注册和遥测。
2. 拆桨验证状态拒绝、去重和失联归零。
3. 安全场地低高度或系留测试。
4. 验证手机锁屏、切后台、热点关闭和机载进程重启。
5. 验证所有异常情况下速度在约 300ms 后归零。
6. 最后进行完整飞行测试。

## 16. 机载端验收标准

- 启动后 2 秒内在 Android 出现。
- 手机热点和普通 Wi-Fi 下均可连接。
- 手机服务重启后无需重启 ROS 2 即可重新注册。
- 同一离散动作重复发送只执行一次。
- 正确返回 ACK 和 ROS 服务执行结果。
- 连续接收并发布 20Hz 速度。
- 乱序速度不会覆盖新速度。
- 300ms 无速度、3 秒无手机心跳后安全归零。
- 不持有控制权的会话无法控制飞行。
- 所有遥测数据报不超过约定大小。
- 畸形 UDP 包、ROS 服务超时和网络切换不会使进程崩溃。
- PX4 SITL 可完成起飞、Offboard 控制、停止、降落和上锁闭环。

## 17. 建议实施顺序

```text
协议模型和测试报文
  → UDP transport 和 hello/heartbeat
  → ROS 状态与遥测上报
  → 控制权管理
  → 离散动作、ACK、去重和 result
  → velocity_body 与 watchdog
  → 假手机/假 ROS 测试
  → PX4 SITL
  → 手机热点
  → PX4 真机
```
