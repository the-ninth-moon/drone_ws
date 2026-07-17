# 相机版 SITL 诊断与修复报告

日期：2026-07-17  
范围：`./run_sim_camera.sh`、`gz_camera_bridge`、`./drone_control.sh`。

## 两个故障

1. PX4 日志只有：

   ```text
   gz_env.sh: line 7: GZ_SIM_RESOURCE_PATH: unbound variable
   ```

   原因是启动脚本启用了 `set -u`，却在 source PX4 环境脚本前没有初始化该变量。

2. 初始化变量后，相机话题能够出现，但起飞时相对高度保持约 0 m。相机模型的
   实际实例名是 `x500_depth_0`，而 `<include merge="true"><uri>x500</uri>`
   继承的电机插件仍使用基础版 `x500_0` 命名空间，电机指令因此不对称。

## 修复方案

- 启动前初始化 `GZ_SIM_RESOURCE_PATH`，并只使用 PX4 自带的相机模型目录，避免
  外部同名模型覆盖。
- 在 `${LOG_DIR}/camera_models/x500` 生成临时覆盖层：复制基础 `x500/model.sdf`，
  将四个电机插件命名空间改为 `x500_depth_<instance>`，并链接原始网格、材质和
  `model.config`。基础模型原文件不被修改。
- 等待 `/depth_camera` 话题出现后才启动 ROS 2 bridge；超时直接失败并指向 PX4
  日志。

## 验证结果

```text
LOG_DIR=/tmp/drone_px4_camera_test3 HEADLESS=1 ./run_sim_camera.sh   PASS
ROS 2 /camera/gazebo/color                                          PASS (~15.9 Hz)
ROS 2 /camera/gazebo/depth                                          PASS (~15.6 Hz)
./drone_control.sh: T -> Offboard -> W -> L -> disarm               PASS
```

普通版仍使用 `./run_sim.sh`，其模型目录和命名空间检查不受相机覆盖层影响。
两套脚本不要同时启动，因为默认共享 UDP 14540 和 PX4 instance 0。

