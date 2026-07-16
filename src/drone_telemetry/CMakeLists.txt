cmake_minimum_required(VERSION 3.8)
project(drone_telemetry)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# ── Library: telemetry_cache (testable without ROS graph) ──
add_library(telemetry_cache SHARED
  src/telemetry_cache.cpp
)
target_include_directories(telemetry_cache PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(telemetry_cache
  rclcpp drone_interfaces sensor_msgs nav_msgs geometry_msgs builtin_interfaces
)

# ── Library: diagnostics_publisher ──
add_library(diagnostics_publisher SHARED
  src/diagnostics_publisher.cpp
)
target_include_directories(diagnostics_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(diagnostics_publisher telemetry_cache)
ament_target_dependencies(diagnostics_publisher
  rclcpp drone_interfaces diagnostic_msgs std_msgs builtin_interfaces
)

# ── Main executable ──
add_executable(telemetry_node
  src/main.cpp
  src/telemetry_node.cpp
)
target_include_directories(telemetry_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(telemetry_node
  telemetry_cache
  diagnostics_publisher
)
ament_target_dependencies(telemetry_node
  rclcpp drone_interfaces sensor_msgs nav_msgs geometry_msgs std_msgs builtin_interfaces
)

# ── Install ──
install(TARGETS
  telemetry_cache
  diagnostics_publisher
  telemetry_node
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

  ament_add_gtest(test_telemetry_cache
    test/test_telemetry_cache.cpp
  )
  target_include_directories(test_telemetry_cache PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(test_telemetry_cache telemetry_cache)
  ament_target_dependencies(test_telemetry_cache
    drone_interfaces sensor_msgs nav_msgs geometry_msgs builtin_interfaces
  )
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(telemetry_cache diagnostics_publisher)
ament_export_dependencies(rclcpp drone_interfaces sensor_msgs nav_msgs diagnostic_msgs
  std_msgs geometry_msgs builtin_interfaces)
ament_package()
