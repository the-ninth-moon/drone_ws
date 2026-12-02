# drone_bringup

存放 ROS 1 `drone_px4.launch` 与 SITL（`config/sitl.yaml`）/ 实机（`config/hardware.yaml`）参数配置。仿真与实机仅切换连接参数，不复制控制逻辑，不启动 `MicroXRCEAgent` 或 `MAVROS`。
