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
| `./start_connect_server` | UDP Control Protocol v2.1 agent；连接新的 drone_server Hub，默认仿真配置，实机使用 ./start_connect_server_hard.sh |
| `./run_vins_hardware.sh` | 用实机 ROS 域启动 VINS-Fusion（`docs/vins_px4.md`） |
| `./run_yopo_hardware.sh` | 用实机 ROS 域启动 YOPO 自主飞行栈（`docs/yopo_hardware.md`） |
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
GPS 定位异常（有星却进不了定点、`COMMAND_DENIED`）见 [docs/gps_positioning.md](docs/gps_positioning.md)。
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

## YOPO 自主飞行

YOPO 策略网络 + `yopo_px4_bridge` 已注册为 `drone_manager` 任务 `yopo_hardware`
（unit `drone-yopo.service`，默认不随开机启动），本地网页 `http://127.0.0.1:8000`
的「YOPO 自主飞行」面板可以启停它并显示 `/sim/odom`、`/depth_image`、
`/drone/cmd_vel` 和目标点状态。详见 [docs/yopo_hardware.md](docs/yopo_hardware.md)。

```bash
./drone_manager/scripts/install                # 新增 unit 后需重跑一次
./drone_manager/scripts/drone-manager start yopo_hardware
```

深度已接入（D435i 640×480 `16UC1`，桥接换算成米并按 78.3°→90° 重映射到
160×96），实测 `/depth_image` 24–30 Hz、`/drone/cmd_vel` ~50 Hz。桥接带安全门：
**收到目标点之前只发零速度**。深度与 VINS 用的 IR 立体共用一相机，两者都锁在
640×480（D435i 的立体模块一次只能跑一种模式），启动顺序无所谓。

> 默认运行方式已改为「**GPS 定位 + YOPO 规划**」：`drone-vins.service` 的
> 开机自启已关闭，飞控参数是 `gps` 预设（`EKF2_EV_CTRL=0`、`EKF2_HGT_REF=1`、
> `EKF2_GPS_CTRL=7`）。需要 VINS 时再手动启动并切换预设。
