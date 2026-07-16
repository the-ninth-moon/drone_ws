cmake_minimum_required(VERSION 3.8)
project(drone_px4_gateway)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# ── Library: coordinate_converter (pure math, testable without ROS) ──
add_library(coordinate_converter SHARED
  src/coordinate_converter.cpp
)
target_include_directories(coordinate_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(coordinate_converter Eigen3::Eigen)
ament_target_dependencies(coordinate_converter geometry_msgs)

# ── Library: timestamp_converter (testable without ROS graph) ──
add_library(timestamp_converter SHARED
  src/timestamp_converter.cpp
)
target_include_directories(timestamp_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(timestamp_converter rclcpp builtin_interfaces)

# ── Library: connection_monitor ──
add_library(connection_monitor SHARED
  src/connection_monitor.cpp
)
target_include_directories(connection_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(connection_monitor rclcpp drone_interfaces)

# ── Library: telemetry_converter ──
add_library(telemetry_converter SHARED
  src/telemetry_converter.cpp
)
target_include_directories(telemetry_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(telemetry_converter
  coordinate_converter
  timestamp_converter
  Eigen3::Eigen
)
ament_target_dependencies(telemetry_converter
  px4_msgs drone_interfaces sensor_msgs nav_msgs geometry_msgs std_msgs
  builtin_interfaces tf2 tf2_geometry_msgs rclcpp
)

# ── Library: px4_transport ──
add_library(px4_transport SHARED
  src/px4_transport.cpp
)
target_include_directories(px4_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(px4_transport rclcpp px4_msgs)

# ── Library: vehicle_command_sender ──
add_library(vehicle_command_sender SHARED
  src/vehicle_command_sender.cpp
)
target_include_directories(vehicle_command_sender PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(vehicle_command_sender rclcpp px4_msgs)

# ── Library: command_ack_tracker ──
add_library(command_ack_tracker SHARED
  src/command_ack_tracker.cpp
)
target_include_directories(command_ack_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(command_ack_tracker rclcpp px4_msgs)

# ── Main executable ──
add_executable(px4_gateway_node
  src/main.cpp
  src/px4_gateway_node.cpp
  src/offboard_session.cpp
)
target_include_directories(px4_gateway_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(px4_gateway_node
  coordinate_converter
  timestamp_converter
  telemetry_converter
  connection_monitor
  px4_transport
  vehicle_command_sender
  command_ack_tracker
  Eigen3::Eigen
)
ament_target_dependencies(px4_gateway_node
  rclcpp px4_msgs drone_interfaces sensor_msgs nav_msgs
  geometry_msgs std_msgs builtin_interfaces
)

# ── Install targets ──
install(TARGETS
  coordinate_converter
  timestamp_converter
  telemetry_converter
  connection_monitor
  px4_transport
  vehicle_command_sender
  command_ack_tracker
  px4_gateway_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

# ── Tests ──
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Coordinate converter tests (no ROS needed)
  ament_add_gtest(test_coordinate_converter
    test/test_coordinate_converter.cpp
  )
  target_include_directories(test_coordinate_converter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EIGEN3_INCLUDE_DIRS}
  )
  target_link_libraries(test_coordinate_converter coordinate_converter Eigen3::Eigen)

  # Timestamp converter tests
  ament_add_gtest(test_timestamp_converter
    test/test_timestamp_converter.cpp
  )
  target_include_directories(test_timestamp_converter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(test_timestamp_converter timestamp_converter)
  ament_target_dependencies(test_timestamp_converter rclcpp builtin_interfaces)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(coordinate_converter timestamp_converter telemetry_converter
  connection_monitor px4_transport)
ament_export_dependencies(rclcpp px4_msgs drone_interfaces sensor_msgs nav_msgs
  geometry_msgs std_msgs builtin_interfaces Eigen3)
ament_package()
