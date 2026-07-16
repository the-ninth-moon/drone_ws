#include "drone_telemetry/telemetry_node.hpp"

#include <utility>

namespace drone::telemetry
{

namespace
{
// Topic name constants (internal input → public output)
constexpr const char* INTERNAL_IMU           = "/drone/internal/fcu/imu";
constexpr const char* INTERNAL_GPS_FIX       = "/drone/internal/fcu/gps_fix";
constexpr const char* INTERNAL_LOCAL_ODOMETRY = "/drone/internal/fcu/local_odometry";
constexpr const char* INTERNAL_BATTERY       = "/drone/internal/fcu/battery";
constexpr const char* INTERNAL_VEHICLE_STATE  = "/drone/internal/fcu/vehicle_state";

constexpr const char* PUBLIC_IMU            = "/drone/telemetry/imu";
constexpr const char* PUBLIC_GPS_FIX        = "/drone/telemetry/gps/fix";
constexpr const char* PUBLIC_LOCAL_ODOMETRY = "/drone/telemetry/local_odometry";
constexpr const char* PUBLIC_BATTERY        = "/drone/telemetry/battery";
constexpr const char* PUBLIC_VEHICLE_STATE  = "/drone/telemetry/vehicle_state";
}  // namespace

TelemetryNode::TelemetryNode(const rclcpp::NodeOptions & options)
  : Node("telemetry_node", options)
{
  cache_ = std::make_shared<TelemetryCache>();
}

void TelemetryNode::declare_parameters()
{
  // Parameters are declared in DiagnosticsPublisher
}

void TelemetryNode::setup_publishers()
{
  // Use reliable QoS for public topics (internal ROS → external consumers)
  auto pub_qos = rclcpp::QoS(5).reliable();
  pub_imu_ = create_publisher<sensor_msgs::msg::Imu>(PUBLIC_IMU, pub_qos);
  pub_gps_fix_ = create_publisher<sensor_msgs::msg::NavSatFix>(PUBLIC_GPS_FIX, pub_qos);
  pub_odometry_ = create_publisher<nav_msgs::msg::Odometry>(PUBLIC_LOCAL_ODOMETRY, pub_qos);
  pub_battery_ = create_publisher<sensor_msgs::msg::BatteryState>(PUBLIC_BATTERY, pub_qos);
  pub_vehicle_state_ = create_publisher<drone_interfaces::msg::VehicleState>(
    PUBLIC_VEHICLE_STATE,
    rclcpp::QoS(1).reliable().transient_local());
}

void TelemetryNode::setup_subscriptions()
{
  // Internal topics: match gateway's Reliable+TransientLocal QoS
  auto sensor_qos = rclcpp::QoS(5).reliable().transient_local();
  auto state_qos = rclcpp::QoS(1).reliable().transient_local();

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
    INTERNAL_IMU, sensor_qos,
    [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { on_imu(msg); });

  sub_gps_fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
    INTERNAL_GPS_FIX, sensor_qos,
    [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) { on_gps_fix(msg); });

  sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
    INTERNAL_LOCAL_ODOMETRY, sensor_qos,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odometry(msg); });

  sub_battery_ = create_subscription<sensor_msgs::msg::BatteryState>(
    INTERNAL_BATTERY, sensor_qos,
    [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) { on_battery(msg); });

  sub_vehicle_state_ = create_subscription<drone_interfaces::msg::VehicleState>(
    INTERNAL_VEHICLE_STATE, state_qos,
    [this](drone_interfaces::msg::VehicleState::ConstSharedPtr msg) { on_vehicle_state(msg); });
}

void TelemetryNode::initialize()
{
  declare_parameters();
  setup_publishers();
  setup_subscriptions();

  diagnostics_ = std::make_unique<DiagnosticsPublisher>(*this, cache_);

  RCLCPP_INFO(get_logger(),
    "Telemetry Node initialized. Subscribing to 5 internal topics, "
    "publishing on public drone/telemetry topics and drone/diagnostics.");
}

// ── Callbacks: validate → cache → forward ──

void TelemetryNode::on_imu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  if (!cache_->update_imu(*msg)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "IMU validation failed — rejected");
    return;
  }
  pub_imu_->publish(*msg);
}

void TelemetryNode::on_gps_fix(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
{
  if (!cache_->update_gps_fix(*msg)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "GPS fix validation failed — rejected");
    return;
  }
  pub_gps_fix_->publish(*msg);
}

void TelemetryNode::on_odometry(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  if (!cache_->update_odometry(*msg)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Odometry validation failed — rejected");
    return;
  }
  pub_odometry_->publish(*msg);
}

void TelemetryNode::on_battery(sensor_msgs::msg::BatteryState::ConstSharedPtr msg)
{
  if (!cache_->update_battery(*msg)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Battery validation failed — rejected");
    return;
  }
  pub_battery_->publish(*msg);
}

void TelemetryNode::on_vehicle_state(drone_interfaces::msg::VehicleState::ConstSharedPtr msg)
{
  if (!cache_->update_vehicle_state(*msg)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "VehicleState validation failed — rejected (timestamp regression?)");
    return;
  }
  pub_vehicle_state_->publish(*msg);
}

}  // namespace drone::telemetry
