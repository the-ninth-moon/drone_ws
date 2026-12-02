# UDP Control Protocol v2.1 机载代理说明（ROS 1）

本文档说明 `tools/drone_client/` 在 ROS 1 Noetic + PX4 平台下实现 **UDP Control Protocol v2.1**（`version = 2`）的职责划分、关键机制与验收标准。

## 1. 模块组成

| 文件 | 职责 |
|---|---|
| `contract.py` | 协议三层无状态真源（wire / schema / semantics），与 `sim_uav` / `drone_server` 逐字节一致 |
| `authority.py` | 时间窗（`WindowBook`）、控制租约（`LeaseBook`）、请求幂等与去重缓存（`DedupCache`，预留急停/降落槽位） |
| `telemetry_reporter.py` | 订阅 `/drone/state`、`/drone/telemetry/*`，生成符合 B501–B509 与 `flight_phase` 语义的 `state` 报文 |
| `v2_executor.py` | 异步封装 `/drone/control/*` ROS 1 服务调用与 `/drone/cmd_vel` TwistStamped 发布 |
| `v2_tasks.py` | `goto`（`wgs84` / `enu`）比例导航引导、到达半径判定与 `state.task` 进度上报 |
| `v2_drone_bridge.py` | 核心状态机 `V2AgentCore` + ROS 1 运行时容器 `DroneV2Bridge` |
| `udp_transport.py` | 非阻塞 UDP 收发封装 |
| `v1_readiness.py` | Offboard 速度通道平滑准入检查（500 ms 竖直速度稳态窗口） |
| `config.sitl.yaml` / `config.yaml` | SITL 与实机代理参数配置（含能力声明与 `timeout_ms` / 高度包络） |

## 2. v2.1 关键特性实现

1. **按动作能力声明超时（`B418`）**：
   - `config.sitl.yaml` / `config.yaml` 中为 `takeoff` 与 `land` 配置 `timeout_ms: 30000`（未配置动作默认回退至 `discrete_timeout_s: 8.0` s）。
   - `hello.capabilities` 原样广播给 Hub，使 Hub 与机载端采用一致的离散结果期限。
2. **四态飞行阶段（`state.facts.flight_phase`）**：
   - 消费 `/drone/state.flight_phase`（来自 `drone_px4_node` 的 MAVSDK `LandedState` 映射），断连/陈旧时置 `null`（`B504`）；
   - 保护 `land` 完成后状态一致性，并在 `flight_phase == "landing"` 期间拒绝新起飞（`LANDING_IN_PROGRESS`）。
3. **航点高度安全包络**：
   - 配置并广播 `capabilities.goto.relative_altitude_m: {min: 0.5, max: 30.0}`；
   - 在 `goto` 预检中对 ENU `up_m` 与 WGS84 `relative_altitude_m` 执行包络检查，越界直接返回 `OUT_OF_RANGE`（`B417`）。
4. **`x-` 厂商扩展**：
   - `contract.py` 支持合规 `x-` 动作、事件码与上报组；
   - 未声明的 `x-*` 动作请求由 `_do_command` 明确以 `result{rejected, UNSUPPORTED_ACTION}` 拒收。

## 3. 测试与验收

```bash
# 离线单测 + 249 条协议向量一致性校验
source /opt/ros/noetic/setup.bash
source devel/setup.bash
PYTHONPATH=tools:$PYTHONPATH python3 -m pytest -v tools/drone_client/tests

# PX4 SITL 在线黑盒 12 场景一致性验收（需先启动 ./run_sim.sh 与 ./start_connect_server）
python3 ../sim_uav/tools/conformance.py --agent 127.0.0.1:8090 --drone-id px4-drone-01 --profile real
```
