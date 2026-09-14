# PX4 软件在环仿真（SITL）使用说明

> **平台**: Jetson Orin Nano Super (ARM64) · Ubuntu 22.04 · ROS2 Humble  
> **PX4**: v1.14.3 · **模拟器**: Gazebo Garden (gz-sim7)  
> **深度相机**: 320×240 RGB + Depth

---

## 目录结构

```
/home/nvidia/PX4/
├── PX4-Autopilot/                     # PX4 v1.14 飞控源码 (已编译)
│   ├── build/px4_sitl_default/        # SITL 编译产物
│   └── Tools/simulation/gz/models/    # Gazebo 模型
├── PX4-gazebo-models/                 # Gazebo 扩展模型
├── ros2_ws/                           # ROS2 工作空间
│   ├── src/
│   │   ├── px4_msgs/                  # PX4 ROS2 消息定义
│   │   └── gz_camera_bridge/          # 相机 → ROS2 桥接 (自定义 C++ 实现)
│   └── install/
├── run_sitl_with_camera.sh            # ★ 一键启动 (PX4 + 深度相机 + ROS2)
├── start_sitl.sh                      # 基础 SITL (无相机, 省内存)
├── stop_sitl.sh                       # 停止所有
└── PX4使用说明.md
```

---

## 快速启动

### 带深度相机（推荐）

```bash
cd ~/PX4
./run_sitl_with_camera.sh
```

一条命令完成：启动 PX4 → 加载 x500+深度相机 → 桥接相机数据到 ROS2。

| ROS2 话题 | 内容 |
|-----------|------|
| `/camera/gazebo/color` | RGB 彩色图像 (320×240) |
| `/camera/gazebo/depth` | 深度图像 (320×240) |

### 基础 SITL（无相机, 省资源）

```bash
cd ~/PX4
./start_sitl.sh
```

---

## 飞行控制

### 起飞高度验收

UDP Control Protocol V1 要求在进入速度控制前实际达到请求的相对起飞高度
（允许误差为 `max(0.2 m, 请求高度的 10%)`）。PX4 的默认
`NAV_MC_ALT_RAD=0.8` m 会把“到达起飞高度”判定得过宽，例如 2 m 请求可能在
约 1.2 m 就结束 Auto Takeoff。

本仓库的 `sitl.yaml` 只在仿真中把该参数设为 `0.2` m。实机配置不会被程序
修改；实机交付/台架验收前，必须确认其 `NAV_MC_ALT_RAD` 不大于所需的高度
误差，并记录实际验证结果。

启动后在 PX4 命令行 `pxh>` 中：

```bash
commander takeoff       # 解锁起飞
commander land          # 降落
commander mode posctl   # 切换 Position 模式
```

也支持通过 QGroundControl (UDP 14550) 操控。

---

## 查看相机数据

```bash
source /opt/ros/humble/setup.bash
source ~/PX4/ros2_ws/install/setup.bash

# 话题列表
ros2 topic list | grep camera

# 频率 (RGB)
ros2 topic hz /camera/gazebo/color

# 查看一帧深度数据
ros2 topic echo --once /camera/gazebo/depth | head -10
```

---

## 停止

```bash
cd ~/PX4
./stop_sitl.sh
```

---

## 端口

| 用途 | 端口 |
|------|------|
| MAVLink (QGC地面站) | UDP 14550 |
| Gazebo Transport (相机桥接) | TCP 127.0.0.1 动态端口 |

---

## 注意事项

- Jetson 仅 3.5GB RAM，默认 headless 模式，无 Gazebo GUI
- `ros_gz_bridge` 在 ARM64 上有兼容性 bug，使用自定义 C++ 桥接 `gz_camera_bridge` 替代
- 相机分辨率降为 320×240 以保障 Jetson 上的帧率
- 深度相机模型内联在 `x500_depth/model.sdf` 中，不依赖外部模型文件
