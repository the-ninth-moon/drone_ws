# 架构速览

## 控制链路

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
             ▲
       CLI / YOPO / 上位机 ROS 2 节点
```

`drone_px4_node` 是唯一可以连接 PX4、读取 MAVLink 遥测和发送飞行命令的程序。
MAVSDK 作为库集成在该节点中，不需要单独启动 MAVLink 代理、MAVROS 或
`MicroXRCEAgent`。

VINS-Fusion 的外部视觉也由该节点转发：`/odometry`（VIO）→ MAVSDK
`mocap.set_odometry` → MAVLink `ODOMETRY` → PX4 EKF2。详见
[vins_px4.md](vins_px4.md)。

## 边界规则

- 上层程序只使用 `/drone/*`；
- PX4 的 MAVLink 消息、连接 URI 和坐标转换只存在于 `drone_px4_node`；
- CLI 是 ROS 2 薄客户端，不保存飞控状态，也不直接操作 MAVSDK；
- SITL 与实机只替换连接参数，不复制控制逻辑；
- ROS 2 话题是本项目对外稳定合同，不暴露 `/fmu/*` 或 `px4_msgs`。

运行方式见 [runtime.md](runtime.md)，SITL 启动见 [sitl.md](sitl.md)。
