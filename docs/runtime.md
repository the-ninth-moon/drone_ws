# 运行时模型（ROS 1 Noetic）

## 1. 仿真模式（SITL + Hub v2.1）

一键启动仿真底座（Gazebo Classic 11 + PX4 v1.14.3 + `drone_px4_node`）：

```bash
HEADLESS=1 ./run_sim.sh   # 纯 SSH / 无显示器模式（默认）
HEADLESS=0 ./run_sim.sh   # 需图形界面时启用 gzclient
```

脚本会检查 PX4 SITL 与 Gazebo Classic 模型路径，自动清除陈旧 socket/锁文件，依次拉起：
1. `gzserver` 并生成 `iris` 飞行器模型；
2. `px4` SITL 实例（UDP MAVLink `14540`）；
3. `roslaunch drone_bringup drone_px4.launch` 启动 `drone_px4_node`。

待日志输出 `PX4 MAVLink connected; ROS 1 interfaces are ready` 后，在另一个终端启动：
- **接入地面端 Hub（推荐）**：`./start_connect_server`（可通过环境变量 `HUB_HOST`、`HUB_PORT`、`LOCAL_PORT` 覆盖目标地址）；
- **仅本机终端遥控**：`./drone_control.sh`。

停止仿真与清理全部子进程：

```bash
./stop_sim.sh
```

## 2. 实机模式

单节点接入实机飞控（默认 `serial:///dev/ttyACM0:921600`）：

```bash
./run_hardware.sh
# 需要配合 Hub 控制时再启动：
./drone_client.sh
```

如需机载开机自启飞控连接与本机应急 Web 面板，见 [使用说明.md](使用说明.md) 中的 systemd 说明。

## 3. 不需要的进程

本架构不启动、也不依赖以下组件：
- `MicroXRCEAgent` / `px4_msgs`；
- `mavros`；
- 独立 MAVLink 转发网关。

## 4. 故障排查顺序

1. 检查 PX4 / Gazebo 与 `drone_px4_node` 日志（默认位于 `/tmp/drone_px4/`）；
2. 验证 `/drone/state` 是否持续发布且 `connected == true`、`armable == true`；
3. 验证 `drone_client` 的 `config*.yaml` 中 `hub_host`/`hub_port` 与 PC 端 `drone_server` 一致，且宿主机/板端防火墙放行对应 UDP 端口；
4. 查看 `drone_client` 日志是否成功完成 `hello` 握手并持续收到 `heartbeat`。
