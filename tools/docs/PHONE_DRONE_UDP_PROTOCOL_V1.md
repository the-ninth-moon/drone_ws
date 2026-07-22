# 手机—机载电脑 UDP 协议 v1

## 1. 目标与边界

本协议用于 Android 控制 App 与无人机机载电脑之间的局域网通信。第一版以 PX4 为主要目标，同时允许 DJI 端通过适配程序实现相同协议。

本协议不让 Android 直接连接 MAVLink。PX4 侧推荐链路如下：

```text
Android App
  UDP/JSON :8081
        ↕
机载电脑网络桥接程序
  ROS 2 /drone/*
        ↕
drone_px4_node
  MAVSDK/MAVLink
        ↕
PX4 飞控
```

第一版不包含视频、云台、航线规划、集群编队和文件传输。

## 2. 传输规则

- 使用 IPv4 UDP。
- JSON 使用 UTF-8 编码。
- Android 监听 `0.0.0.0:8081`。
- 机载电脑主动向配置的手机 IP 和端口发送 `hello`。
- 单个 UDP 数据报建议不超过 1200 字节，禁止依赖 IP 分片传输大对象。
- 多字节数值直接使用 JSON number，不传字符串形式的数字。
- 机载电脑与手机不得因为未知消息、缺失字段或错误 JSON 崩溃。
- 未经协议定义的额外字段应被忽略，以便后续兼容扩展。

## 3. 通用消息结构

```json
{
  "version": 1,
  "type": "hello",
  "drone_id": "px4-drone-01",
  "session_id": "550e8400-e29b-41d4-a716-446655440000",
  "sequence": 1,
  "timestamp_ms": 1234567890,
  "data": {}
}
```

字段定义：

| 字段 | 类型 | 说明 |
|---|---|---|
| `version` | integer | 协议版本，第一版固定为 `1` |
| `type` | string | 消息类型 |
| `drone_id` | string | 无人机稳定标识，重启后保持不变 |
| `session_id` | string | 发送进程每次启动时生成的随机 UUID |
| `sequence` | integer | 当前发送会话中单调递增的消息序号 |
| `timestamp_ms` | integer | 发送方时间，仅用于日志和诊断，不参与唯一性判断 |
| `data` | object | 消息负载 |

消息唯一标识为：

```text
session_id + sequence
```

双方不得只使用 `sequence` 去重，因为进程重启后序号可以重新开始。

## 4. 注册与在线状态

### 4.1 `hello`

机载端启动后每秒发送一次，收到手机心跳后可以降低发送频率。

```json
{
  "version": 1,
  "type": "hello",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 1,
  "timestamp_ms": 1234567890,
  "data": {
    "vehicle": "PX4",
    "hostname": "px4-drone-01",
    "ssh_port": 22,
    "capabilities": [
      "arm",
      "disarm",
      "takeoff",
      "land",
      "offboard",
      "velocity_body"
    ]
  }
}
```

手机使用 UDP 数据包的实际源 IP 和源端口作为回复地址，不信任负载中声明的网络地址。

### 4.2 `heartbeat`

手机向已注册无人机发送：

```json
{
  "version": 1,
  "type": "heartbeat",
  "drone_id": "px4-drone-01",
  "session_id": "android-session-uuid",
  "sequence": 30,
  "timestamp_ms": 1234567890,
  "data": {}
}
```

机载端返回 `heartbeat_response`。推荐手机每秒发送一次心跳：

- 手机超过 15 秒未收到机载端任何有效消息：将无人机标记为离线。
- 机载端超过 3 秒未收到手机心跳：速度归零并释放控制权。
- 心跳超时不得直接触发降落；是否触发 PX4 failsafe 由机载端和 PX4 参数决定。

## 5. 控制权

同一时刻只允许一个 Android `session_id` 持有某架无人机的控制权。

### 5.1 `control_acquire`

```json
{
  "version": 1,
  "type": "control_acquire",
  "drone_id": "px4-drone-01",
  "session_id": "android-session-uuid",
  "sequence": 40,
  "timestamp_ms": 1234567890,
  "data": {}
}
```

机载端通过 `command_result` 返回是否取得控制权。控制权发生变化前必须先将速度归零。

### 5.2 `control_release`

手机停止服务、切换当前无人机或主动退出控制时发送。机载端收到后立即归零并释放控制权。

## 6. 离散动作

### 6.1 `action`

第一版动作名称：

- `arm`
- `disarm`
- `takeoff`
- `land`
- `offboard_start`
- `offboard_stop`

起飞示例：

```json
{
  "version": 1,
  "type": "action",
  "drone_id": "px4-drone-01",
  "session_id": "android-session-uuid",
  "sequence": 51,
  "timestamp_ms": 1234567890,
  "data": {
    "action": "takeoff",
    "altitude_m": 2.0
  }
}
```

### 6.2 `command_ack`

机载端完成基本校验并接收动作后立即回复：

```json
{
  "version": 1,
  "type": "command_ack",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 80,
  "timestamp_ms": 1234567890,
  "data": {
    "request_session_id": "android-session-uuid",
    "request_sequence": 51
  }
}
```

ACK 仅代表机载端收到请求，不代表 PX4 已经执行成功。

### 6.3 `command_result`

ROS 2 服务完成后返回：

```json
{
  "version": 1,
  "type": "command_result",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 81,
  "timestamp_ms": 1234567890,
  "data": {
    "request_session_id": "android-session-uuid",
    "request_sequence": 51,
    "success": true,
    "message": "accepted"
  }
}
```

离散动作可靠性规则：

- Android 等待 ACK，超时后使用相同 `session_id + sequence` 重发。
- 机载端必须去重，重复数据报不得重复执行动作。
- 机载端缓存近期动作结果；收到重复请求时重新发送 ACK 和缓存的结果。
- Android 界面必须区分“已送达”和“执行成功”。

## 7. 连续速度控制

### 7.1 `velocity_body`

```json
{
  "version": 1,
  "type": "velocity_body",
  "drone_id": "px4-drone-01",
  "session_id": "android-session-uuid",
  "sequence": 125,
  "timestamp_ms": 1234567890,
  "data": {
    "forward_m_s": 1.0,
    "right_m_s": 0.2,
    "up_m_s": 0.0,
    "yaw_clockwise_rad_s": 0.3
  }
}
```

字段语义：

| 字段 | 正方向 |
|---|---|
| `forward_m_s` | 机头方向向前 |
| `right_m_s` | 机体右侧 |
| `up_m_s` | 竖直向上 |
| `yaw_clockwise_rad_s` | 从上方观察顺时针 |

美国手 Mode 2 映射：

| 摇杆 | 输出 |
|---|---|
| 左杆 X | `yaw_clockwise_rad_s` |
| 左杆 Y | `up_m_s` |
| 右杆 X | `right_m_s` |
| 右杆 Y | `forward_m_s` |

机载桥接端转换到 ROS FLU：

```text
Twist.linear.x  = forward_m_s
Twist.linear.y  = -right_m_s
Twist.linear.z  = up_m_s
Twist.angular.z = -yaw_clockwise_rad_s
frame_id        = "base_link"
```

速度消息规则：

- Android 推荐以 20Hz 发送。
- 速度消息不重传；旧速度没有重传价值。
- 机载端丢弃当前控制会话中的重复或乱序速度包。
- 机载端必须验证所有数值为有限值，拒绝 NaN、Infinity 和明显异常值。
- 机载端应用最终速度限幅。
- 300ms 未收到有效速度时，机载端向 `/drone/cmd_vel` 发布零速度。
- 手机松杆、切后台、切换无人机或停止服务时立即发送零速度。

## 8. 状态和遥测

### 8.1 `vehicle_state`

建议 5Hz：

```json
{
  "version": 1,
  "type": "vehicle_state",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 200,
  "timestamp_ms": 1234567890,
  "data": {
    "connected": true,
    "armed": true,
    "in_air": true,
    "landed": false,
    "offboard": true,
    "failsafe": false,
    "flight_mode": "OFFBOARD",
    "status": "connected",
    "relative_altitude_m": 2.1
  }
}
```

### 8.2 `telemetry`

建议 10Hz。第一版至少包含位置和速度；无数据字段可省略：

```json
{
  "version": 1,
  "type": "telemetry",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 201,
  "timestamp_ms": 1234567890,
  "data": {
    "latitude_deg": 31.939,
    "longitude_deg": 118.7896,
    "absolute_altitude_m": 120.0,
    "position_enu_m": {"east": 0.0, "north": 0.0, "up": 2.1},
    "velocity_enu_m_s": {"east": 0.0, "north": 0.0, "up": 0.0}
  }
}
```

### 8.3 `battery`

建议 1Hz：

```json
{
  "version": 1,
  "type": "battery",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 202,
  "timestamp_ms": 1234567890,
  "data": {
    "voltage_v": 22.4,
    "current_a": 3.2,
    "remaining_percent": 78.0
  }
}
```

## 9. 错误处理

`error` 用于报告无法关联到离散命令结果的一般协议错误：

```json
{
  "version": 1,
  "type": "error",
  "drone_id": "px4-drone-01",
  "session_id": "onboard-session-uuid",
  "sequence": 300,
  "timestamp_ms": 1234567890,
  "data": {
    "code": "UNSUPPORTED_MESSAGE",
    "message": "unsupported message type"
  }
}
```

日志中不得把畸形数据无限量写入文件，避免通过 UDP 消耗存储空间。

## 10. 安全要求

- 真机飞行前必须在私有热点或可信局域网内使用。
- 生产版本应加入预共享密钥和消息认证；未实现认证的构建必须明确标记为开发版本。
- 起飞、降落和控制权命令必须验证目标 `drone_id`。
- 机载端是速度限制、状态检查和失联保护的最终责任方。
- 手机端的界面限制不能替代机载端安全校验。

## 11. 兼容策略

- 未知额外字段：忽略。
- 未知消息类型：回复错误或忽略，但不能崩溃。
- `version != 1`：拒绝控制消息，并报告不支持的版本。
- DJI 端如果需要接入，应适配本文定义的语义；协议不保留旧 `vstick` 字段交换行为。

## 12. 最小协议验收

- 机载端启动后 2 秒内完成注册。
- 重复起飞数据报只执行一次。
- Android 能区分 ACK 与执行结果。
- 速度消息能持续达到 20Hz。
- 乱序速度不会覆盖较新的速度。
- 300ms 无有效速度后输出归零。
- 手机心跳丢失后归零并释放控制权。
- 非法 JSON、超长数据报和未知字段不会导致进程崩溃。
