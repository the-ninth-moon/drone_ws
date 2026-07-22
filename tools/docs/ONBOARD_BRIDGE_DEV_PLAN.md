# 机载电脑 UDP 桥接程序 (`tools/drone_client/`) 开发计划

## Context

需要在机载电脑上开发一个薄接口包装程序，作为 Android 控制 App（UDP/JSON over WiFi）与现有 ROS 2 `/drone/*` 接口之间的桥梁。

- Android 手机监听 `0.0.0.0:8081/UDP`，机载端主动发 `hello` 注册
- 通信协议见 `PHONE_DRONE_UDP_PROTOCOL_V1.md`
- 需求规格见 `PX4_ONBOARD_BRIDGE_REQUIREMENTS.md`
- 该程序**不得**直接使用 MAVSDK，只能调用 `/drone/*` ROS 2 接口
- `drone_px4_node` 是速度限制、状态检查和失联保护的第二层防线

## 文件结构

```
tools/drone_client/
├── __init__.py              # 空文件
├── __main__.py              # 入口: rclpy.init() → DroneBridge.spin()
├── protocol.py              # v1 消息编解码（纯函数，零依赖）
├── udp_transport.py         # UDP socket 收发（非阻塞）
├── control_lease.py         # 控制权租约管理
├── command_executor.py      # 离散动作执行 + 去重缓存
├── telemetry_reporter.py    # ROS 话题订阅 + 线程安全快照 + 限频上报
├── drone_bridge.py          # 主节点: 组装所有组件、定时器、生命周期
├── config.yaml              # 默认配置（含手机 IP/端口、限幅、频率）
└── test_phone_sim.py        # 假手机 CLI 测试工具（可选，用于联调）
```

## 模块设计

### 1. `protocol.py` — 协议编解码（纯函数）

职责：将 v1 协议的 JSON 消息与 Python dict 互相转换，不含任何 I/O 或 ROS 依赖。

```
encode_hello(drone_id, session_id, seq, ...)        → JSON bytes
encode_heartbeat_response(drone_id, session_id, seq) → JSON bytes
encode_command_ack(drone_id, session_id, seq, ...)   → JSON bytes
encode_command_result(drone_id, session_id, seq, ...) → JSON bytes
encode_vehicle_state(drone_id, session_id, seq, ...) → JSON bytes
encode_telemetry(drone_id, session_id, seq, ...)     → JSON bytes
encode_battery(drone_id, session_id, seq, ...)       → JSON bytes
encode_error(drone_id, session_id, seq, code, msg)   → JSON bytes

parse_message(raw_bytes) → dict | None   # 返回通用消息结构或解析失败返回 None
validate_message(msg) → bool, str        # 校验版本、必填字段、类型
```

关键规则：
- 所有 encode 函数负责填充通用字段 (version=1, drone_id, session_id, sequence, timestamp_ms, data)
- `parse_message` 容错：非法 JSON、缺字段、超长数据报不抛异常，返回 None
- 未知额外字段忽略

### 2. `udp_transport.py` — UDP 收发

```python
class UdpTransport:
    def __init__(self, phone_host: str, phone_port: int, local_port: int = 0)
    def start()                             # 创建 socket，绑定本地端口
    def send(data: bytes)                   # 发送到配置的手机地址
    def recv(timeout: float = 0.0) -> bytes | None  # 非阻塞接收
    def close()                             # 关闭 socket
```

- 使用 `socket.socket(socket.AF_INET, socket.SOCK_DGRAM)`
- `recv` 使用 `settimeout` + `select` 实现非阻塞
- 每次收到消息记下实际来源地址，后续回复到同一地址

### 3. `control_lease.py` — 控制权管理

```python
class ControlLease:
    def acquire(session_id: str) -> bool    # 尝试获取控制权
    def release(session_id: str)            # 释放控制权
    def release_if_held_by(session_id: str) # 仅当是该 session 时释放
    def is_held_by(session_id: str) -> bool # 当前是否由该 session 持有
    def is_active() -> bool                 # 是否有有效持有者
    def update_heartbeat(session_id: str)   # 刷新心跳时间
    def check_timeout(timeout_s: float) -> bool  # 检查心跳是否超时，超时则释放
```

规则：
- 同一时刻仅一个 Android session 持有控制权
- `acquire`: 无人持有时直接获得；自己已持有时返回 True；他人持有时返回 False
- 心跳超时 (`phone_heartbeat_timeout_s`, 默认 3s) 自动释放

### 4. `command_executor.py` — 离散动作执行

```python
class CommandExecutor:
    def __init__(self, node: Node, lease: ControlLease)
    def execute(session_id: str, sequence: int, action: str, params: dict)
        → (ack_sent: bool, result_sent: bool, result_success: bool, result_message: str)
```

执行流程（对应需求文档 9.2 节）：
1. 校验协议版本、drone_id、控制权
2. 校验动作名称和参数（起飞高度 0.5~20m）
3. 去重检查：`(session_id, sequence)` 已处理过 → 重发缓存结果
4. 状态检查：PX4 未连接拒绝、已在空中拒绝起飞、未满足条件拒绝 offboard
5. 回复 `command_ack`
6. 异步提交 ROS 2 服务调用（不阻塞 UDP 接收）
7. 服务返回后发送 `command_result`
8. 缓存结果（LRU，上限 256 条，5 分钟 TTL）

动作映射（协议 → ROS 2 服务）：

| action | ROS 2 服务 | 请求 |
|---|---|---|
| arm | `/drone/control/arm` | `SetBool(data=True)` |
| disarm | `/drone/control/arm` | `SetBool(data=False)` |
| takeoff | `/drone/control/takeoff` | `Takeoff(altitude_m=...)` |
| land | `/drone/control/land` | `Trigger()` |
| offboard_start | `/drone/control/offboard` | `SetBool(data=True)` |
| offboard_stop | `/drone/control/offboard` | `SetBool(data=False)` |

### 5. `telemetry_reporter.py` — 遥测聚合上报

```python
class TelemetryReporter:
    def __init__(self, node: Node)
    def start()                            # 创建 ROS 订阅
    def get_vehicle_state() → dict         # 线程安全快照
    def get_telemetry() → dict
    def get_battery() → dict
```

- 订阅 `/drone/state`、`/drone/telemetry/odometry`、`/drone/telemetry/battery`
- 回调中更新线程安全快照（`threading.Lock`）
- 按需求文档频率上报：`vehicle_state` 5Hz、`telemetry` 10Hz、`battery` 1Hz
- 无数据时省略字段，不发送虚构值

### 6. `drone_bridge.py` — 主节点

```python
class DroneBridge(Node):
    def __init__(self)
        # 1. ROS 2: 创建 cmd_vel publisher、service clients、telemetry reporter
        # 2. UDP: 创建 UdpTransport、发送首条 hello
        # 3. 状态: ControlLease、CommandExecutor、session UUID、序列号
        # 4. 定时器:
        #    - hello_timer:      1Hz（手机响应后可降至更低频率）
        #    - telemetry_timer:  上报 vehicle_state(5Hz)/telemetry(10Hz)/battery(1Hz)
        #    - watchdog_timer:   50Hz 检查心跳超时 + 速度超时
        #    - udp_recv_timer:   50Hz 从接收队列处理消息
```

定时器设计：
- `_hello_timer`: 每秒检查是否需要发 hello（手机未响应或心跳已超时）
- `_report_vehicle_state`: 5Hz 发送 `vehicle_state`
- `_report_telemetry`: 10Hz 发送 `telemetry`
- `_report_battery`: 1Hz 发送 `battery`
- `_watchdog_timer`: 50Hz 检查速度超时（300ms）和心跳超时（3s），触发时归零并释放
- `_process_incoming`: 50Hz 从接收队列取消息并分发给对应处理器

速度控制流程：
1. UDP 收到 `velocity_body` → 校验（有限值、控制权、序号单调递增）
2. 转换坐标：`forward/right/up/cw → FLU TwistStamped(frame_id="base_link")`
3. 应用机载端限幅后发布到 `/drone/cmd_vel`
4. 更新最后速度时间戳
5. 300ms 无新速度 → 发布零速度
6. 心跳超时 → 发布零速度 + 释放控制权

### 7. `__main__.py` — 入口

```python
def main():
    # 解析命令行参数: --config (YAML 路径)
    # 加载配置
    # rclpy.init()
    # drone_bridge = DroneBridge(config)
    # rclpy.spin(drone_bridge)
```

## 配置 (`config.yaml`)

```yaml
drone_client:
  drone_id: "px4-drone-01"
  phone_host: "192.168.43.1"       # 手机热点默认网关
  phone_port: 8081
  local_port: 0                    # 0 = 系统分配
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
  capabilities:
    - arm
    - disarm
    - takeoff
    - land
    - offboard
    - velocity_body
```

## 关键设计决策

1. **不创建 ROS 2 包，而是独立脚本**：放在 `tools/drone_client/`，通过 `python3 -m drone_client` 运行（类似 `drone_web`），不依赖 colcon build。简化部署。

2. **主线程 = rclpy.spin，UDP 收包用后台线程**：UDP 接收线程将原始数据推入 `queue.Queue`，ROS 定时器（50Hz）从队列取消息处理。这样 ROS 服务调用、话题发布都在 ROS 线程安全的环境中执行。

3. **去重只对离散动作，不对速度**：速度消息乱序直接丢弃（序号单调递增），不重传旧速度。

4. **两阶段确认**：手机发 action → 桥接回复 `command_ack`（已接收）→ ROS 服务完成后回复 `command_result`（执行结果）。

5. **双层安全防线**：桥接层是第一层（校验、限幅、watchdog），`drone_px4_node` 的 CommandStore 是第二层（独立 300ms 归零）。

## 实施顺序

1. `protocol.py` — 纯数据模型和编解码，可独立单元测试
2. `udp_transport.py` — UDP 收发
3. `control_lease.py` — 控制权管理
4. `telemetry_reporter.py` — ROS 话题订阅和快照
5. `command_executor.py` — 离散动作执行 + 去重
6. `drone_bridge.py` — 主节点组装所有组件
7. `__main__.py` + `config.yaml` — 入口和配置
8. `test_phone_sim.py` — 假手机测试工具（可选）

## 启动方式

```bash
# 先启动 PX4 仿真
./run_sim.sh

# 再启动桥接程序
python3 -m drone_client --config tools/drone_client/config.yaml

# 或在 drone_bringup launch 中随 drone_px4_node 一起启动
```

## 验证方案

1. **协议层验证**：编写测试 JSON 样本，验证编解码、缺字段、类型错误、未知版本等容错行为（需求文档 15.1 节）
2. **假 ROS 接口验证**：用 `rclpy` 的测试工具模拟 `/drone/*` 话题和服务，验证映射正确性
3. **假手机验证**：`test_phone_sim.py` 发送 UDP 消息，验证 hello/heartbeat/控制权/动作/速度全流程
4. **PX4 SITL 闭环**：完整流程 — 手机注册 → 控制权 → 解锁 → 起飞 → Offboard → 速度控制 → 松杆归零 → 心跳中断归零 → 恢复 → 降落 → 上锁
