# drone_interfaces

存放标准 ROS 1 消息不能表达的控制与状态接口（禁止暴露 PX4 内部消息类型）：

- `msg/VehicleState.msg`：飞控连接、解锁/空中/落地标志、四态 `flight_phase`、飞行模式、健康状态与相对高度。
- `srv/Takeoff.srv`：指定相对起飞高度的服务定义。
