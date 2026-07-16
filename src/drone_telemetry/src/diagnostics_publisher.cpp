#include "drone_telemetry/diagnostics_publisher.hpp"
#include "drone_telemetry/telemetry_cache.hpp"

#include <string>

namespace drone::telemetry
{

DiagnosticsPublisher::DiagnosticsPublisher(
  rclcpp::Node & node, std::shared_ptr<TelemetryCache> cache)
  : node_(node)
  , cache_(std::move(cache))
{
  pub_ = node_.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/drone/diagnostics", rclcpp::QoS(1).reliable());

  // Declare parameters
  node_.declare_parameter("diagnostics_rate_hz", 1.0);
  node_.declare_parameter("imu_stale_warn_s", 0.2);
  node_.declare_parameter("gps_stale_warn_s", 2.0);
  node_.declare_parameter("odom_stale_warn_s", 0.5);
  node_.declare_parameter("battery_stale_warn_s", 2.0);
  node_.declare_parameter("vehicle_state_stale_warn_s", 2.0);
  node_.declare_parameter("vehicle_state_stale_error_s", 15.0);

  // Load from parameters
  imu_stale_warn_ = node_.get_parameter("imu_stale_warn_s").as_double();
  gps_stale_warn_ = node_.get_parameter("gps_stale_warn_s").as_double();
  odom_stale_warn_ = node_.get_parameter("odom_stale_warn_s").as_double();
  battery_stale_warn_ = node_.get_parameter("battery_stale_warn_s").as_double();
  vehicle_state_stale_warn_ = node_.get_parameter("vehicle_state_stale_warn_s").as_double();
  vehicle_state_stale_error_ = node_.get_parameter("vehicle_state_stale_error_s").as_double();

  const double rate_hz = node_.get_parameter("diagnostics_rate_hz").as_double();
  timer_ = node_.create_wall_timer(
    std::chrono::duration<double>(1.0 / rate_hz),
    [this]() { publish_diagnostics(); });
}

diagnostic_msgs::msg::DiagnosticStatus DiagnosticsPublisher::make_status(
  int8_t level, const std::string & name, const std::string & message)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = level;
  status.name = name;
  status.message = message;
  status.hardware_id = "drone_telemetry";
  return status;
}

void DiagnosticsPublisher::publish_diagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = node_.now();

  // ── px4_connection ──
  if (cache_->has_valid_vehicle_state()) {
    auto vs = cache_->get_vehicle_state();
    if (vs.connected) {
      array.status.push_back(make_status(
        diagnostic_msgs::msg::DiagnosticStatus::OK,
        "px4_connection", "PX4 connected, telemetry fresh"));
    } else {
      array.status.push_back(make_status(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        "px4_connection", "PX4 disconnected or telemetry stale"));
    }
  } else {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "px4_connection", "No vehicle_state received yet"));
  }

  // ── imu_freshness ──
  const double imu_age = cache_->seconds_since_last_imu();
  if (std::isinf(imu_age)) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "imu_freshness", "No IMU data received"));
  } else if (imu_age > imu_stale_warn_) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "imu_freshness", "IMU data stale (" + std::to_string(imu_age) + "s)"));
  } else {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "imu_freshness", "IMU data fresh"));
  }

  // ── gps_freshness ──
  const double gps_age = cache_->seconds_since_last_gps_fix();
  if (std::isinf(gps_age)) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "gps_freshness", "No GPS data received"));
  } else if (gps_age > gps_stale_warn_) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "gps_freshness", "GPS data stale (" + std::to_string(gps_age) + "s)"));
  } else {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "gps_freshness", "GPS data fresh"));
  }

  // ── odometry_freshness ──
  const double odom_age = cache_->seconds_since_last_odometry();
  if (std::isinf(odom_age)) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "odometry_freshness", "No odometry data received"));
  } else if (odom_age > odom_stale_warn_) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "odometry_freshness", "Odometry data stale (" + std::to_string(odom_age) + "s)"));
  } else {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "odometry_freshness", "Odometry data fresh"));
  }

  // ── battery_health ──
  const double bat_age = cache_->seconds_since_last_battery();
  if (std::isinf(bat_age)) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "battery_health", "No battery data received"));
  } else if (!cache_->has_valid_battery()) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "battery_health", "Battery data invalid"));
  } else if (bat_age > battery_stale_warn_) {
    auto bat = cache_->get_battery();
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "battery_health",
      "Battery " + std::to_string(bat.voltage) + "V, " +
      std::to_string(static_cast<int>(bat.percentage * 100)) + "%, stale (" +
      std::to_string(bat_age) + "s)"));
  } else {
    auto bat = cache_->get_battery();
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "battery_health",
      "Battery " + std::to_string(bat.voltage) + "V, " +
      std::to_string(static_cast<int>(bat.percentage * 100)) + "%"));
  }

  // ── vehicle_state freshness ──
  const double vs_age = cache_->seconds_since_last_vehicle_state();
  if (std::isinf(vs_age)) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::STALE,
      "vehicle_status_freshness", "No vehicle_state received"));
  } else if (vs_age > vehicle_state_stale_error_) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "vehicle_status_freshness", "Vehicle state severely stale (" +
      std::to_string(vs_age) + "s)"));
  } else if (vs_age > vehicle_state_stale_warn_) {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "vehicle_status_freshness", "Vehicle state stale (" +
      std::to_string(vs_age) + "s)"));
  } else {
    array.status.push_back(make_status(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "vehicle_status_freshness", "Vehicle state fresh"));
  }

  pub_->publish(std::move(array));
}

}  // namespace drone::telemetry
