# UDP Control Protocol V1 机载 Agent（P1）

权威协议在 drone_server 的 `docs/UDP Control Protocol v1.0.md`。本目录的实现严格使用其中的线上 `version: 1`，不兼容旧手机报文；旧 `altitude_m`、`offboard_start`、摇杆轴字段和旧 `success` 结果字段都会被拒绝。

## P1 构成

- `v1_contract.py`：1200 B 上限、UTF-8、重复键、深度、信封及 14 类消息的严格校验和编码。
- `v1_agent_state.py`：agent 签发 300 ms `control_window`、3 s lease 心跳、lease 代次和速度截止时间。
- `v1_command_executor.py`：V1 动作名到既有 ROS 服务的异步映射、去重、状态前置条件和停止优先级。
- `v1_drone_bridge.py`：候选 ROS 2 agent。它限制控制源为配置的 Hub 地址/端口，桥接 UDP 与 `/drone/*` ROS 接口。
- `v1_test_controller.py`：独立的手动测试 Hub；不是未来的 `drone_server`。
- `config.v1.example.yaml`：V1 的新配置语义。`hub_*` 指控制 Hub，不再称 phone。

## 本地静态测试

在工作区根目录执行：

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="tools:${PYTHONPATH}" python3 -m unittest discover -s tools/drone_client/tests -v
```

测试包含协议样例、假时钟的窗口/lease/速度超时，以及假 ROS 服务的动作前置条件和起飞高度映射。它们不启动飞控。

## 启用前条件

默认 `drone_client.sh` 仍启动旧桥接；这是刻意的安全保留。启用 V1 前必须完成：

1. 审查并应用 `config.v1.example.yaml` 的 Hub 地址、限值与能力；不要在源文件里硬编码地址。
2. 重新构建 `drone_interfaces`，因为 `VehicleState` 增加了 `health_known` 与 `failsafe_known` 有效性标志。
3. 通过专用启动入口运行候选 agent，并在 SITL 使用 `v1_test_controller.py` 完成完整闭环：

   ```bash
   PYTHONPATH=tools python3 -m drone_client --config tools/drone_client/config.v1.sitl.yaml
   ```
4. 仅在 P2 SITL、故障注入和台架验收记录通过后，才替换默认入口或接入真机。

候选测试 Hub 示例（仅在已受控的 SITL 环境）：

```bash
PYTHONPATH=tools python3 -m drone_client.v1_test_controller --port 8081 --drone-id px4-drone-01
```

控制顺序为：`acquire` → `arm` → `takeoff 2` → 确认状态达到目标高度 → `velocity_control_start` → `velocity ...` → `land` → `disarm` → `release`。`takeoff` 绝不会隐式 arm。

## 统一启动入口

在 `drone_ws` 根目录使用：

```bash
./start_connect_server
```

它启动的就是上述 V1 agent；SITL 和实机使用完全相同的 UDP V1、ROS 接口和控制
逻辑。启动前只需保证相应的 SITL 或实机 PX4/ROS 栈已经运行。

脚本顶部的 `V1_HUB_HOST` 与 `V1_HUB_PORT` 是唯一需要为连接目标修改的默认值：本机
SITL 为 `127.0.0.1:8081`，实机或另一台局域网 Hub 则填 Hub 的 LAN IP 和 UDP 端口。
也可不修改文件而临时覆盖：

```bash
V1_HUB_HOST=192.168.1.10 V1_HUB_PORT=8081 ./start_connect_server
```

SITL 的 `run_sim.sh` 与此脚本默认使用 ROS Domain `42`，可与本机真实飞控图安全
并存。硬件连接必须显式使用其 PX4/ROS 栈所在的 domain，例如默认 domain 0：

```bash
V1_ROS_DOMAIN_ID=0 V1_HUB_HOST=192.168.1.10 ./start_connect_server
```
