#ifndef DRONE_TELEMETRY__TELEMETRY_CACHE_HPP_
#define DRONE_TELEMETRY__TELEMETRY_CACHE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/vehicle_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <chrono>
#include <mutex>
#include <string>

namespace drone::telemetry
{

/**
 * @brief Validates and caches incoming telemetry from drone/internal/fcu.
 *
 * Each message type has a validate_* method that checks for NaN/Inf,
 * unreasonable values, and timestamp regressions. Valid messages are stored
 * in the cache and marked with the latest arrival time (steady_clock).
 *
 * Thread-safe: all public methods acquire a lock.
 */
class TelemetryCache
{
public:
  TelemetryCache();

  // ── Validation + caching (one per message type) ──

  /// Validate and cache an IMU message. Returns false if rejected.
  bool update_imu(const sensor_msgs::msg::Imu & msg);

  /// Validate and cache a NavSatFix message.
  bool update_gps_fix(const sensor_msgs::msg::NavSatFix & msg);

  /// Validate and cache an Odometry message.
  bool update_odometry(const nav_msgs::msg::Odometry & msg);

  /// Validate and cache a BatteryState message.
  bool update_battery(const sensor_msgs::msg::BatteryState & msg);

  /// Validate and cache a VehicleState message.
  bool update_vehicle_state(const drone_interfaces::msg::VehicleState & msg);

  // ── Accessors (return copies, thread-safe) ──

  sensor_msgs::msg::Imu get_imu() const;
  sensor_msgs::msg::NavSatFix get_gps_fix() const;
  nav_msgs::msg::Odometry get_odometry() const;
  sensor_msgs::msg::BatteryState get_battery() const;
  drone_interfaces::msg::VehicleState get_vehicle_state() const;

  /// Whether we have received and cached at least one valid message of this type.
  bool has_valid_imu() const;
  bool has_valid_gps_fix() const;
  bool has_valid_odometry() const;
  bool has_valid_battery() const;
  bool has_valid_vehicle_state() const;

  // ── Staleness ──

  /// Seconds since the last valid message of the given type (INFINITY if never).
  double seconds_since_last_imu() const;
  double seconds_since_last_gps_fix() const;
  double seconds_since_last_odometry() const;
  double seconds_since_last_battery() const;
  double seconds_since_last_vehicle_state() const;

private:
  mutable std::mutex mutex_;

  // Cached messages
  sensor_msgs::msg::Imu imu_;
  sensor_msgs::msg::NavSatFix gps_fix_;
  nav_msgs::msg::Odometry odometry_;
  sensor_msgs::msg::BatteryState battery_;
  drone_interfaces::msg::VehicleState vehicle_state_;

  // Validity flags
  bool has_imu_{false};
  bool has_gps_fix_{false};
  bool has_odometry_{false};
  bool has_battery_{false};
  bool has_vehicle_state_{false};

  // Last arrival times (steady_clock)
  rclcpp::Time last_imu_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_gps_fix_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_odometry_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_battery_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_vehicle_state_time_{0, 0, RCL_STEADY_TIME};

  // Previous timestamp for regression detection
  rclcpp::Time prev_vehicle_state_stamp_{0, 0, RCL_ROS_TIME};

  mutable rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  // Validation helpers
  static bool is_finite_quaternion(const sensor_msgs::msg::Imu & msg);
  static bool is_finite_vector3(double x, double y, double z);
  static bool in_range(double val, double min, double max);
};

}  // namespace drone::telemetry

#endif  // DRONE_TELEMETRY__TELEMETRY_CACHE_HPP_
