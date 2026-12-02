# PX4 软件在环仿真（SITL）使用说明

> **平台**: Jetson Orin NX (ARM64) · Ubuntu 20.04 · **ROS 1 Noetic**  
> **PX4**: v1.14.3 · **模拟器**: Gazebo Classic 11 (`gzserver` / `iris`)

---

## 机载仿真目录结构

```text
/home/nvidia/PX4/PX4-Autopilot/
├── build/px4_sitl_default/bin/px4                       # PX4 v1.14.3 SITL 可执行文件
├── Tools/simulation/gazebo-classic/setup_gazebo.bash    # Gazebo Classic 环境变量脚本
└── Tools/simulation/gazebo-classic/sitl_gazebo-classic/
    ├── models/iris/iris.sdf                             # 默认四旋翼仿真模型
    └── worlds/empty.world                               # 默认仿真世界
```

---

## 快速启动与停止

```bash
cd ~/drone_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash

# 一键无头启动 Gazebo Classic + PX4 SITL + drone_px4_node
HEADLESS=1 ./run_sim.sh

# 另一终端启动 UDP Control Protocol v2.1 代理（对接地面 Hub）
./start_connect_server

# 停止并清理全部仿真进程与陈旧 socket/锁文件
./stop_sim.sh
```

如需图形界面可在具备 `DISPLAY` 环境下设置 `HEADLESS=0 ./run_sim.sh`。

---

## 协议 v2.1 实飞/SITL 关键特性说明

1. **起降超时声明（`B418`）**：PX4 在真实气动/地面效应下起飞（至 2.5–5 m）与降落触地锁桨常超过 8 秒。本工作区在 `tools/drone_client/config*.yaml` 为 `takeoff` 和 `land` 声明了 `timeout_ms: 30000`，Hub 会按该声明值跟踪离散动作结果，避免 8 s 误报 `RESULT_UNKNOWN`。
2. **四态飞行阶段（`state.facts.flight_phase`）**：`drone_px4_node` 直接订阅 MAVSDK `telemetry.LandedState`，通过 `VehicleState.flight_phase` 向代理上报 `"ground"` / `"taking_off"` / `"airborne"` / `"landing"`，消除 PX4 降落阶段 `in_air` 先变 `false` 导致的落地误判与过渡态并发竞态。
3. **航点高度安全包络（`capabilities.goto.relative_altitude_m`）**：默认限值为 `[0.5, 30.0]` m（可根据场地调整），超限目标直接返回 `result{rejected, OUT_OF_RANGE}`，不做静默裁剪（`B417`）。
4. **速度通道平稳准入门控**：进入 Offboard 速度控制要求飞控状态新鲜、已解锁、已离地、无已知 failsafe 且竖直速度连续 `500 ms` 稳定在 `±0.35 m/s` 内。

---

## 常用检查与命令行操作

```bash
# 查看 ROS 1 话题与实时飞行阶段
rostopic list | grep '^/drone/'
rostopic echo /drone/state

# 在 pxh 控制台（或 QGC UDP 14550）也可手动观察状态
```

- MAVLink 地面站（QGroundControl）：UDP `14550`
- MAVSDK 机载接入端口：UDP `14540`
- `drone_client` UDP Control Protocol v2.1 默认端口：本地 `8090` <-> Hub `8081`
