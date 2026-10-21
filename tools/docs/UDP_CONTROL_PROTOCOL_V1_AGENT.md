# UDP Control Protocol V1 机载 Agent

权威协议与具体 JSON 命令格式位于 `~/drone_server/docs/` 的 [V1 文档索引](../../../drone_server/docs/README.md)。本目录的实现严格使用其中的线上 `version: 1`，不兼容旧手机报文；旧 `altitude_m`、`offboard_start`、摇杆轴字段和旧 `success` 结果字段都会被拒绝。

## 实现组成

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

## 使用与安全边界

使用前审查 `config.v1.example.yaml` 中的 Hub 地址、限值与能力；不要在源码中硬编码地址。`VehicleState` 的 `health_known` 与 `failsafe_known` 用于明确状态是否可信。

候选测试 Hub 示例（仅在已受控的 SITL 环境）：

```bash
PYTHONPATH=tools python3 -m drone_client.v1_test_controller --port 8081 --drone-id px4-drone-01
```

控制顺序为：`acquire` → `arm` → `takeoff 2` → 确认已离地且飞行稳定 → `velocity_control_start` → `velocity ...` → `land` → `disarm` → `release`。`takeoff` 绝不会隐式 arm。

`goto x y [z]` 是本地 ENU 目标点（相对 Home，单位 m；z 缺省 2.0），agent 会把它发布到
`/move_base_simple/goal` 交给 YOPO 局部规划器；前置条件为已解锁且已离地。它本身不产生
速度，YOPO 与 `yopo_px4_bridge` 必须已启动并处于 offboard，目标才会被执行。

`reboot` 是单独的实机维护动作：只有 `config.v1.hardware.yaml` 声明它，且 agent 会要求
飞控已连接、已上锁、已落地。执行前归零，成功后自动失效当前 lease；飞控重新连接后必须
重新取得控制权。SITL 配置不声明该能力，发送该动作会得到 `UNSUPPORTED_ACTION`。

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

实机需要重启飞控能力时，额外指定硬件配置：

```bash
V1_ROS_DOMAIN_ID=0 V1_AGENT_CONFIG=tools/drone_client/config.v1.hardware.yaml ./start_connect_server
```
