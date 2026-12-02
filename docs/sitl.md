# PX4 SITL 仿真与一致性验收（Orin NX · ROS 1）

## 仿真栈组成

```text
Gazebo Classic 11 (gzserver, iris 模型)
        ↕ 仿真传感器/执行器
PX4 v1.14.3 (px4_sitl_default, MAVLink UDP 14540)
        ↕ MAVSDK-Python
drone_px4_node (ROS 1 Noetic, /drone/*)
        ↕
tools/drone_client (UDP Control Protocol v2.1, UDP 8090 <-> Hub 8081)
```

关键路径与启动器配置集中在 `run_sim.sh`、`stop_sim.sh` 与 `src/drone_bringup/config/sitl.yaml`：
- `connection_uri`: 默认 `udpin://0.0.0.0:14540`
- `simulation`: `true`
- `sitl_takeoff_altitude_acceptance_m`: `0.25`（补偿 Gazebo Classic + PX4 默认 `MIS_TAKEOFF_ALT` / 爬升收敛尾差）

## 日常启动与停止

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash

# 启动无头仿真
HEADLESS=1 ./run_sim.sh

# 另一个终端启动 v2.1 代理
./start_connect_server

# 结束后清理全部仿真进程（px4 / gzserver / gzclient / drone_px4_node）
./stop_sim.sh
```

## 最小闭环与协议验收

1. **基础 ROS 1 流程回归**：
   ```bash
   python3 tools/simple_test/sitl_flow_test.py
   ```
2. **UDP Control Protocol v2.1 黑盒 12 场景验收**：
   运行 `sim_uav/tools/conformance.py --profile real`（会按实机减速时间和能力声明中的 `timeout_ms: 30000` 等待起降与急停）：
   ```bash
   python3 ../sim_uav/tools/conformance.py \
     --agent 127.0.0.1:8090 \
     --drone-id px4-drone-01 \
     --profile real
   ```
   验收通过标准为 `12/12 scenarios passed`，且全程无协议格式/语义违规报文。

## 常见问题排查

1. **`gzserver` 启动报已有实例或模型卡住**：先执行 `./stop_sim.sh` 清理残留进程与 `/tmp/px4-sock-*`；确认 `GAZEBO_MODEL_DATABASE_URI=""` 已生效（避免离线拉取远端模型超时）。
2. **`arm` 被 `NOT_ARMABLE` 拒绝**：PX4 SITL 启动后需等待 EKF2 与 Home 初始化完成（通常 10–25 秒），待 `rostopic echo -n1 /drone/state` 显示 `connected: True` 且 `armable: True` 后再测试起飞。
3. **起飞/降落时间较长**：在 `tools/drone_client/config.sitl.yaml` 中已按 v2.1 `B418` 为 `takeoff` 和 `land` 声明 `timeout_ms: 30000`，配合 `--profile real` 可避免误判超时。
