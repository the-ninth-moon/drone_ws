# 架构速览（ROS 1 Noetic · Protocol v2.1）

## 控制链路

```text
PX4 SITL / PX4 实机
        │ MAVLink UDP / Serial
        ▼
drone_px4_node（MAVSDK + ROS 1 Noetic）
        ├── /drone/telemetry/*
        ├── /drone/state               （含四态 flight_phase）
        ├── /drone/cmd_vel
        └── /drone/control/*
             ▲
             ├── tools/drone_client    （UDP Control Protocol v2.1 Hub 接入代理）
             └── drone_control / 上层 ROS 1 规划节点（如 YOPO）
```

`drone_px4_node` 是唯一可以直接连接 PX4、读取 MAVLink 遥测和发送飞行命令的 ROS 1 节点。MAVSDK 作为库集成在该节点内部，不需要单独启动 MAVLink 代理、MAVROS 或 `MicroXRCEAgent`。

## 核心边界规则

1. **ROS 接口隔离**：所有上层节点和代理只通过 `/drone/*` 通信，不直接依赖 `/fmu/*`、`px4_msgs` 或 MAVSDK。
2. **坐标规范统一**：ROS 1 与 UDP v2.1 状态对外暴露 ENU 位置/速度（及顺时针偏航航向角 `heading_deg`）；UDP 速度控制指令使用机体系 FRD，由 `drone_client` 转为 ROS FLU 后交 `drone_px4_node` 转为 PX4 NED/Body 设定点。
3. **单一控制权与租约保护**：正常接入 `drone_server` 运营控制时，由 `drone_client` 执行 v2.1 窗口（`window`）、租约（`lease`）、幂等去重（`dedup`）、超时（`B418` `timeout_ms`）与包络拒收（`B417`）。
4. **SITL 与实机代码同源**：仿真和实机共用全部节点与协议栈，仅通过 `src/drone_bringup/config/{sitl,hardware}.yaml` 与 `tools/drone_client/config{.sitl,}.yaml` 切换参数。

完整接口定义见 [开发指南.md](开发指南.md) 与 [UDP Control Protocol v2.1 Agent 文档](../tools/docs/UDP_CONTROL_PROTOCOL_V2_AGENT.md)。
