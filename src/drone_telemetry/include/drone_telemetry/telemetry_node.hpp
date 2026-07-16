#ifndef DRONE_TELEMETRY__TELEMETRY_NODE_HPP_
#define DRONE_TELEMETRY__TELEMETRY_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/vehicle_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <memory>
#include <string>

#include "drone_telemetry/diagnostics_publisher.hpp"
#include "drone_telemetry/telemetry_cache.hpp"

namespace drone::telemetry
{

/**
 * @brief Subscribes to drone/internal/fcu, validates, caches, and republishes
 *        valid data on public drone/telemetry topics.
 *
 * Owns TelemetryCache (shared with DiagnosticsPublisher) and
 * DiagnosticsPublisher. Does NOT depend on px4_msgs or access fmu topics.
 */
class TelemetryNode : public rclcpp::Node
{
public:
  explicit TelemetryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Initialize subscriptions and publishers. Call after construction.
  void initialize();

private:
  std::shared_ptr<TelemetryCache> cache_;
  std::unique_ptr<DiagnosticsPublisher> diagnostics_;

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                     pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr               pub_gps_fix_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr                   pub_odometry_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr            pub_battery_;
  rclcpp::Publisher<drone_interfaces::msg::VehicleState>::SharedPtr       pub_vehicle_state_;

  // Subscriptions
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr            sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr      sub_gps_fix_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr          sub_odometry_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr   sub_battery_;
  rclcpp::Subscription<drone_interfaces::msg::VehicleState>::SharedPtr sub_vehicle_state_;

  // Callbacks
  void on_imu(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void on_gps_fix(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  void on_odometry(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void on_battery(sensor_msgs::msg::BatteryState::ConstSharedPtr msg);
  void on_vehicle_state(drone_interfaces::msg::VehicleState::ConstSharedPtr msg);

  // Setup
  void declare_parameters();
  void setup_publishers();
  void setup_subscriptions();
};

}  // namespace drone::telemetry

#endif  // DRONE_TELEMETRY__TELEMETRY_NODE_HPP_
