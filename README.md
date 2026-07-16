# Robot OS 2 / PX4 Onboard Control System
## 项目说明

基于 PX4 uXRCE-DDS 的机载电脑飞行控制中间件，运行在 ROS 2 Humble / Jetson Orin Nano Super 上。

### 开发阶段

当前处于 **阶段 7 完成**（CLI 已完成，核心系统可运行），参见[开发指南](./开发指南.md)和[开发日志](./开发日志.md)。

### 快速构建

```bash
source /opt/ros/humble/setup.bash
cd ~/drone_ws
colcon build --symlink-install
source install/setup.bash
```

### 项目结构

```
src/
├── drone_interfaces/    # ROS 2 自定义消息/服务/动作 ✅
├── drone_px4_gateway/   # PX4 DDS 网关 ✅
├── drone_telemetry/     # 遥测处理 ✅
├── drone_control/       # 控制核心 ✅
├── drone_cli/           # 命令行工具 ✅
├── drone_network/       # 上位机 gRPC 模块（待实现）
├── drone_bringup/       # Launch 配置（待实现）
└── drone_sim_tests/     # SITL 验收测试（待实现）
docs/                    # 设计文档
deploy/systemd/          # systemd 单元文件
```
