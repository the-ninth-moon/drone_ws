# Drone ROS 1 Control Stack (`drone_ws`)

面向 Jetson Orin NX（Ubuntu 20.04 + **ROS 1 Noetic**）的 PX4 机载控制系统与 **UDP Control Protocol v2.1** 机载代理工作区。节点通过 MAVLink/MAVSDK 连接 PX4 飞控，将遥测与飞行控制抽象为统一的 `/drone/*` ROS 1 接口，并由 `tools/drone_client` 与地面端 `drone_server`（Hub v2.1）完成长时闭环通信。

## Git 分支说明

| 分支 / 标签 | 平台与协议 | 说明 |
|---|---|---|
| `master`（主分支） | Ubuntu 20.04 · ROS 1 Noetic · **Protocol v2.1** | 当前机载实机与 PX4 v1.14.3 Gazebo Classic SITL 主线实现 |
| `ros2-humble` | Ubuntu 22.04 · ROS 2 Humble · Protocol v1.0 | 历史 ROS 2 平台分支，保留早期部署与硬件兼容代码 |
| `v1.0-ros2`（tag） | Ubuntu 22.04 · ROS 2 Humble · Protocol v1.0 | ROS 2 v1.0 归档里程碑标签 |
| `v2.1-ros1`（tag） | Ubuntu 20.04 · ROS 1 Noetic · Protocol v2.1 | ROS 1 + PX4 SITL v2.1 验收通过里程碑标签 |

---

## 快速开始（ROS 1 Noetic）

```bash
# 1. 安装 Python 依赖
python3 -m pip install --user -r requirements.txt

# 2. catkin 构建
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash

# 3. 启动 PX4 v1.14.3 + Gazebo Classic 11 无头仿真与 drone_px4_node
HEADLESS=1 ./run_sim.sh

# 4. 另开终端：启动 UDP Control Protocol v2.1 机载代理（连接 Hub）
./start_connect_server        # 默认使用 config.sitl.yaml，可通过 HUB_HOST/HUB_PORT 覆盖

# 5. 停止全部仿真进程
./stop_sim.sh
```

## 控制与调试入口

| 入口 | 说明 |
|---|---|
| `./run_sim.sh` / `./stop_sim.sh` | 一键拉起/停止 Gazebo Classic (`iris`) + PX4 v1.14.3 SITL + `drone_px4_node` |
| `./start_connect_server` | UDP Control Protocol v2.1 agent（默认连接 `127.0.0.1:8081`，适用于 SITL 联调） |
| `./drone_client.sh` | 使用 `tools/drone_client/config.yaml` 启动 v2.1 agent（适用于实机连接 LAN Hub） |
| `./run_hardware.sh` | 仅启动实机 MAVLink 连接节点（默认 `serial:///dev/ttyACM0:921600`） |
| `./start_fly_hardware_with_web.sh` | 实机：同时启动飞控节点与机载本地调试 Web 面板 |
| `./stop_fly_hardware_with_web.sh` | 仅停止当前实机连接和 Web 面板（保留 systemd 自启配置） |
| `./disable_fly_hardware_autostart.sh` | 停止并禁用实机开机自启服务 |
| `sudo ./install_autostart.sh` | 安装 systemd 开机自启服务（`--uninstall` 卸载） |
| `./drone_control.sh` | 终端 WASD 键盘直控（`T` 起飞，WASD 移动，`L` 降落） |
| `./drone_web.sh` | 本机轻量 Flask 调试面板（注意：Hub v2.1 集群控制请使用 `drone_server` Web） |
| `tools/simple_test/sitl_flow_test.py` | ROS 1 `/drone/*` 接口端到端冒烟回归脚本 |

---

## 系统架构

```text
PX4 SITL (Gazebo Classic) / PX4 实机
        │ MAVLink UDP / Serial (MAVSDK-Python)
        ▼
drone_px4_node (ROS 1 Noetic)
        ├── /drone/telemetry/{odometry, imu, gps/fix, battery}
        ├── /drone/state               (含 flight_phase 四态)
        ├── /drone/cmd_vel             (Offboard 20 Hz 速度设定点)
        └── /drone/control/{arm, takeoff, land, offboard, reboot}
             ▲
             │ ROS 1 内部边界
             ▼
tools/drone_client (UDP Control Protocol v2.1 Agent)
        │ UDP Datagram (Window + Lease + Dedup + v2.1 capabilities/facts)
        ▼
drone_server (Hub v2.1)
```

---

## 目录结构

```text
src/
├── drone_interfaces/    # ROS 1 自定义消息 (VehicleState.msg 含 flight_phase) 与服务 (Takeoff.srv)
├── drone_px4_node/      # 唯一 PX4 MAVSDK 所有者 + ENU/FLU↔PX4 转换 + Offboard 流
└── drone_bringup/       # roslaunch 文件与 SITL/实机 YAML 参数配置
tools/
├── drone_client/        # UDP Control Protocol v2.1 机载代理、契约校验与单元测试
├── drone_web/           # 本机轻量 Flask 调试面板
├── simple_test/         # 终端直控与 ROS 1 SITL 流程测试
└── docs/                # V2.1 机载代理架构与验收文档
docs/                    # 使用说明、PX4 仿真指南、开发指南与开发日志
```

---

## 离线与在线验收

```bash
# 1. 机载代理单元测试 + 249 条 v2.1 契约向量门禁
source /opt/ros/noetic/setup.bash
source devel/setup.bash
PYTHONPATH=tools:$PYTHONPATH python3 -m pytest -v tools/drone_client/tests

# 2. 启动仿真与 v2.1 代理后，执行黑盒 12 场景一致性验收（需搭配 sim_uav/tools/conformance.py）
python3 ../sim_uav/tools/conformance.py --agent 127.0.0.1:8090 --drone-id px4-drone-01 --profile real
```

更多说明见 [docs/使用说明.md](docs/使用说明.md)、[docs/开发指南.md](docs/开发指南.md) 与 [tools/docs/UDP_CONTROL_PROTOCOL_V2_AGENT.md](tools/docs/UDP_CONTROL_PROTOCOL_V2_AGENT.md)。
