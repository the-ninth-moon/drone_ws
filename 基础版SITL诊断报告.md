# 基础版 SITL 起飞故障诊断报告

日期：2026-07-17  
范围：`./run_sim.sh` + `./drone_control.sh`，不包含深度相机版本。

## 现象

PX4 与 MAVLink 能建立连接，按 `T` 后电机旋转，但无人机不上升；此前还可能在
Ctrl-C 退出时出现 `publisher's context is invalid`。

## 根因

相机实验修改了 PX4 自带 `x500` 模型的电机插件命名空间：

```xml
<!-- 错误（当前环境） -->
<robotNamespace>__model__</robotNamespace>
```

当前 PX4 v1.14/Gazebo Garden 组合需要 instance 0 的具体命名空间
`x500_0`。错误值会导致电机速度话题有数据，但插件没有对模型施加正确、对称的
推力，因此只能看到螺旋桨旋转。

## 修复

1. `/home/nvidia/PX4/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf`
   的四个电机插件均恢复为 `<robotNamespace>x500_0</robotNamespace>`。
2. `run_sim.sh` 固定基础版的 Gazebo 模型搜索路径为 PX4 自带模型目录，并在启动
   前检查 `x500_0` 命名空间；错误时立即退出并给出提示。
3. `tools/drone_control.py` 在 ROS context 已关闭时跳过停止速度发布，避免 Ctrl-C
   退出 traceback。

## 验证

本轮实际运行结果：

```text
./run_sim.sh                         PASS
MAVLink connected / ROS 2 ready      PASS
./drone_control.sh + T               PASS
进入 Offboard                        PASS
W 前进指令                           PASS（命令已发送）
L 自动降落                           PASS
自动上锁                             PASS
退出后残留 PX4/Gazebo 进程           NONE
```

若将来重新安装或更新 PX4 模型，先运行 `./run_sim.sh`；脚本会在命名空间不符合
要求时阻止启动，避免再次出现“连接正常但无法起飞”的假象。

