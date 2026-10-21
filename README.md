# Drone ROS 2 Control Stack

这是面向 PX4 机载计算机的 ROS 2 控制系统重构工作区，通过 MAVLink/MAVSDK 连接
PX4 飞控，将遥测和控制能力暴露为统一的 `/drone/*` ROS 2 接口。

## 快速开始

```bash
# 安装依赖
python3 -m pip install --user -r requirements.txt

# 构建
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 仿真启动
./run_sim.sh          # 默认 Gazebo GUI
HEADLESS=1 ./run_sim.sh  # 无头模式

# V1 网页控制：先在 drone_server 启动 Hub，再在此终端启动同一份 V1 agent
./start_connect_server

# 控制方式
./drone_control.sh    # 终端 WASD 控制（推荐）
./drone_web.sh        # Web 浏览器控制面板 → http://localhost:8000
```

## 控制方式

| 入口 | 说明 |
|---|---|
| `./drone_control.sh` | 终端键盘控制，按 T 自动起飞，WASD 飞行，L 降落 |
| `./drone_web.sh` | Flask Web 面板，8 方向按钮（按下持续/松开停止），一键起飞/降落；维护区可重启飞控或重启 VINS |
| `./start_connect_server` | UDP Control Protocol V1 agent；连接新的 drone_server Hub，仿真和实机共用 |
| `./start_fly_hardware_with_web.sh` | 实机：一条命令同时启动飞控连接和 Web 面板 |
| `./stop_fly_hardware_with_web.sh` | 只停止当前实机连接和 Web 面板（保留开机自启） |
| `./disable_fly_hardware_autostart.sh` | 取消开机自启（停止服务并禁用自启） |
| `sudo ./install_autostart.sh` | 安装开机自启服务，联网后自动启动实机连接和 Web 面板 |
| `tools/sitl_flow_test.py` | SITL 自动化回归测试 |

## 架构

```
PX4 SITL / PX4 实机
        │ MAVLink UDP / Serial
        ▼
drone_px4_node (MAVSDK + ROS 2)
        │
        ├── /drone/telemetry/odometry, imu, gps/fix, battery
        ├── /drone/state
        ├── /drone/cmd_vel
        └── /drone/control/arm, takeoff, land, offboard, reboot
             ▲
       drone_control / drone_web / YOPO / 上位机
```

## 项目结构

```
src/
├── drone_interfaces/    # ROS 2 自定义消息和服务
├── drone_px4_node/      # 唯一 MAVSDK 连接 + 控制核心
└── drone_bringup/       # launch 文件和 SITL/实机参数配置
tools/
├── drone_control.py     # 终端 WASD 飞控
├── sitl_flow_test.py    # 自动化回归测试
└── drone_web/           # Web 控制面板 (Flask + SSE)
docs/                    # 使用说明、架构、运行时、SITL 与 PX4 文档
```

详细文档见 [docs/使用说明.md](docs/使用说明.md)、[docs/architecture.md](docs/architecture.md)、[docs/runtime.md](docs/runtime.md) 和 [docs/sitl.md](docs/sitl.md)。
新的 V1 网页入口位于 `drone_server`，不要用旧 `drone_web.sh` 进行 V1 联调。

## VINS-Fusion 外部视觉

实机接入 VINS-Fusion（D435i 双目 + IMU）到 PX4 EKF2 的说明见
[docs/vins_px4.md](docs/vins_px4.md)。机载侧走 MAVSDK `mocap.set_odometry`，
复用同一条飞控串口，不需要 MAVROS 或 uXRCE-DDS：

```bash
./run_vins_hardware.sh                 # 用实机 ROS 域启动 VINS
python3 tools/vins_px4_params.py       # 只读查看 EKF2_EV_* 参数
python3 tools/vins_mount_calibrate.py  # 标定相机/IMU 安装旋转
```
