cmake_minimum_required(VERSION 3.8)
project(drone_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# libuuid
find_library(UUID_LIBRARY uuid REQUIRED)

# ── Library: flight_state_machine (ROS-independent) ──
add_library(flight_state_machine SHARED
  src/flight_state_machine.cpp
)
target_include_directories(flight_state_machine PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# ── Library: safety_guard (ROS-independent) ──
add_library(safety_guard SHARED
  src/safety_guard.cpp
)
target_include_directories(safety_guard PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(safety_guard flight_state_machine)

# ── Library: velocity_controller (ROS-independent) ──
add_library(velocity_controller SHARED
  src/velocity_controller.cpp
)
target_include_directories(velocity_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# ── Library: command_arbiter (uses libuuid, no ROS deps) ──
add_library(command_arbiter SHARED
  src/command_arbiter.cpp
)
target_include_directories(command_arbiter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(command_arbiter ${UUID_LIBRARY})

# ── Library: fcu_command_client ──
add_library(fcu_command_client SHARED
  src/fcu_command_client.cpp
)
target_include_directories(fcu_command_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(fcu_command_client)
ament_target_dependencies(fcu_command_client rclcpp drone_interfaces)

# ── Library: takeoff_action_server ──
add_library(takeoff_action_server SHARED
  src/takeoff_action_server.cpp
)
target_include_directories(takeoff_action_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(takeoff_action_server
  flight_state_machine safety_guard command_arbiter fcu_command_client ${UUID_LIBRARY})
ament_target_dependencies(takeoff_action_server rclcpp rclcpp_action drone_interfaces)

# ── Library: land_action_server ──
add_library(land_action_server SHARED
  src/land_action_server.cpp
)
target_include_directories(land_action_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(land_action_server
  flight_state_machine safety_guard command_arbiter fcu_command_client ${UUID_LIBRARY})
ament_target_dependencies(land_action_server rclcpp rclcpp_action drone_interfaces)

# ── Main executable ──
add_executable(control_node
  src/main.cpp
  src/control_node.cpp
)
target_include_directories(control_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(control_node
  flight_state_machine
  safety_guard
  velocity_controller
  takeoff_action_server
  land_action_server
  command_arbiter
  fcu_command_client
  ${UUID_LIBRARY}
)
ament_target_dependencies(control_node rclcpp rclcpp_action drone_interfaces nav_msgs std_msgs builtin_interfaces)

# ── Install ──
install(TARGETS
  flight_state_machine safety_guard velocity_controller
  takeoff_action_server land_action_server
  command_arbiter fcu_command_client control_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

# ── Tests ──
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_flight_state_machine test/test_flight_state_machine.cpp)
  target_include_directories(test_flight_state_machine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_flight_state_machine flight_state_machine)

  ament_add_gtest(test_command_arbiter test/test_command_arbiter.cpp)
  target_include_directories(test_command_arbiter PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_command_arbiter command_arbiter ${UUID_LIBRARY})

  ament_add_gtest(test_velocity_controller test/test_velocity_controller.cpp)
  target_include_directories(test_velocity_controller PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_velocity_controller velocity_controller)

  ament_add_gtest(test_safety_guard test/test_safety_guard.cpp)
  target_include_directories(test_safety_guard PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_safety_guard safety_guard flight_state_machine)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(flight_state_machine safety_guard command_arbiter fcu_command_client)
ament_package()
