# drone_px4_node

唯一的 PX4 MAVLink/MAVSDK 所有者。当前使用 Python `rclpy` 和 MAVSDK-Python，负责建立连接、遥测桥接、离散命令、Offboard
设定点、坐标转换和安全检查。

不负责 CLI、网络、YOPO、任务规划或多源仲裁。上层程序不得直接使用 MAVSDK 或
MAVLink，只能使用 `/drone/*` ROS 2 接口。
