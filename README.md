# Drone ROS 2 Control Stack

这是面向 PX4 机载计算机的 ROS 2 控制系统重构工作区。

当前目标是先建立一个小而稳定的最小闭环：通过 MAVLink/MAVSDK 读取 PX4 遥测、发布
ROS 2 遥测、执行解锁/起飞/降落、接收速度命令并通过 Offboard 控制飞行。详细设计和
开发顺序见 [开发指南.md](开发指南.md)。

MAVSDK 集成在唯一的 `drone_px4_node` 中，不需要单独运行 MicroXRCEAgent、MAVROS
或 MAVLink 代理。上层 CLI、YOPO 和其他程序只使用 `/drone/*` ROS 2 接口。

旧实现已本地归档至 `archive/legacy_2026-07-16/`，不会参与新架构的构建或提交。
