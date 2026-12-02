# drone_px4_node

唯一的 PX4 MAVLink/MAVSDK 所有者（ROS 1 Noetic `rospy` + MAVSDK-Python），负责建立飞控连接、遥测桥接（含 `LandedState` → `flight_phase`）、离散动作服务、20 Hz Offboard 速度流、坐标转换与安全检查。

不负责 CLI、UDP 网络租约仲裁或任务规划；上层程序与 `tools/drone_client` 仅通过 `/drone/*` ROS 1 接口与其交互。
