# UDP Control Protocol V1 — P2 SITL 验收记录

日期：2026-09-14。范围仅为本机 PX4 SITL；不构成真机放飞授权。

## 冻结基线

- 协议：`drone_server/docs/UDP Control Protocol v1.0.md`，线上字段 `version: 1`。
- 机载实现：`drone_ws` Git commit `7a68bdd`（含前置实现基线 `65785ae`、`616cf11`、`cc23193`）。
- PX4：本机 v1.14.3 / Gazebo Garden x500。

## SITL 闭环结果

以下操作全部经 V1 UDP 传输；测试 Hub 不调用 ROS 或 MAVSDK：

```text
hello / control_window
→ control_acquire / lease
→ arm
→ takeoff(2 m)
→ 实际相对高度 >= 1.8 m
→ velocity_control_start
→ 四轴 body velocity 输入
→ 300 ms 无速度输入 watchdog
→ velocity_control_stop
→ land → disarm → control_release
```

结果：`V1_SITL_FLOW_PASS`。

## 高度精度结论

排查中发现 PX4 默认 `NAV_MC_ALT_RAD=0.8 m` 会在距请求起飞高度约 0.8 m
时结束 Auto Takeoff。历史流程只检查 `in_air`，没有检查请求高度，因此未暴露
此差异。V1 不降低其 `max(0.2 m, 10%)` 高度准备条件；`sitl.yaml` 只对 SITL
设置 `NAV_MC_ALT_RAD=0.2 m`。真机不由程序改参，台架验收必须记录该参数及实际
高度误差。

## 故障注入回归

本次共有 23 个 V1 单元/假 ROS 测试和 92 条跨仓库权威报文样例通过。覆盖：

- 300 ms control window 过期、速度超时归零；
- 3 秒心跳失联释放 lease，旧 lease/旧控制者无权继续控制，新控制者可获取；
- 心跳重复或乱序不能续租；
- agent 重启后的旧 `target_session_id` 被拒绝；
- 重复的执行中动作只调用一次 ROS 服务（ACK/result 丢失后的同序号重传）；
- 停止/降落使较晚返回的动作结果成为 `RESULT_UNKNOWN`，不会重新激活控制；
- ROS 服务异常映射为 `EXECUTION_FAILED`。

## 验证命令

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH="$PWD/tools:${PYTHONPATH}" python3 -m unittest discover -s tools/drone_client/tests -v
colcon build --packages-select drone_px4_node drone_bringup
HEADLESS=1 ./run_sim.sh
# 另一个终端：启动 config.v1.sitl.yaml 的 agent
PYTHONPATH="$PWD/tools:${PYTHONPATH}" python3 -m drone_client.v1_sitl_flow --altitude 2.0
```

真机验收、P3 Hub 及公网链路不在本阶段范围内。

## 冻结后运行时修复（2026-09-14）

- PX4 在电池估算尚未初始化时可能发布负数、超过 100% 或非有限的 `BatteryState` 值。
  V1 agent 现将其报告为 `null`（未知）或跳过整帧，而不是让遥测编码异常终止控制、
  心跳和速度 watchdog。
- UDP 接收线程在 shutdown 与 socket close 并发时安全退出；ROS 已失效时不再因最终
  零速度发布打印 traceback。
- 新增两项电池遥测回归；完整 V1 测试现为 25 项，另通过四秒 agent 启动/SIGINT
  退出检查。该修复不改变 V1 wire 合同或飞行动作语义。

## SITL 与真机 ROS 隔离（2026-09-14）

- 本机同时存在串口真机 `drone_px4_node` 与 SITL 时，二者不能共享默认 ROS Domain，
  否则 `/drone/*` 的遥测和服务可能混线。
- `run_sim.sh` 和 `start_connect_server` 现默认使用 ROS Domain `42`；真机 agent 必须
  显式设置为其真实飞控栈的 domain（例如 `V1_ROS_DOMAIN_ID=0`）。在隔离实例启动前，
  禁止从网页发送控制动作。
