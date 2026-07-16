# 运行时模型

## 仿真

一键入口为：

```bash
./run_sim.sh
```

默认会显示 Gazebo GUI；脚本负责启动 PX4 SITL 和 `drone_px4_node`，后者通过 MAVSDK
连接 PX4 的 MAVLink UDP 端点。启动成功后会等待并明确提示 MAVLink/ROS 2 接口已就绪。
没有图形环境时使用 `HEADLESS=1 ./run_sim.sh`。然后在另一个终端运行
`./drone_control.sh`，按 `T` 起飞后使用 WASD/U/I 控制，按 `L` 或 `Ctrl-C` 自动降落。

```text
PX4 SITL ── MAVLink UDP ──> drone_px4_node ── ROS 2 ──> drone_control / YOPO
```

脚本会启动 PX4 SITL 和 `drone_px4_node`，并在退出时清理这两个子进程。启动后可在
另一终端运行 `tools/sitl_flow_test.py` 或 `./drone_control.sh`。

## 实机

入口为：

```bash
./run_hardware.sh
```

实机由 `drone_px4_node` 打开配置中的串口或 UDP 地址。CLI、YOPO 和未来上位机仍然
只连接 ROS 2，不需要知道飞控连接方式。使用前先在 `src/drone_bringup/config/hardware.yaml`
中填写设备路径或覆盖 `connection_uri` 参数。

## 不需要的进程

新方案不启动以下组件：

- `MicroXRCEAgent`；
- `start_ros2_bridge.sh`；
- MAVROS；
- 任何独立的 MAVLink 转发器。

PX4 内部的 MAVLink 模块仍然存在，但它属于 PX4 固件的一部分，不是本项目需要单独
打开的窗口。

## 诊断顺序

1. 确认 PX4 SITL 或实机正在运行；
2. 确认 `drone_px4_node` 的 MAVLink URI 和 PX4 端口配置一致；
3. 查看节点的连接状态和重连日志；
4. 检查 `/drone/state` 是否为 `connected=true`；
5. 再检查遥测话题和控制服务；
6. 最后启动 CLI 或 YOPO。
