cmake_minimum_required(VERSION 3.8)
project(drone_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

set(msg_files
  msg/VehicleState.msg
  msg/ControlStatus.msg
  msg/VelocityCommand.msg
)

set(srv_files
  srv/AcquireControl.srv
  srv/ReleaseControl.srv
  srv/Arm.srv
  srv/SetFlightMode.srv
  srv/ReturnToLaunch.srv
  srv/FcuArm.srv
  srv/FcuSetMode.srv
  srv/FcuReturnToLaunch.srv
  srv/FcuTakeoff.srv
  srv/FcuLand.srv
)

set(action_files
  action/Takeoff.action
  action/Land.action
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
