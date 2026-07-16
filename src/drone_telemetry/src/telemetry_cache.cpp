#include "drone_telemetry/telemetry_cache.hpp"

#include <cmath>
#include <limits>

namespace drone::telemetry
{

TelemetryCache::TelemetryCache() = default;

// ── Validation helpers ──

bool TelemetryCache::is_finite_quaternion(const sensor_msgs::msg::Imu & msg)
{
  return std::isfinite(msg.orientation.w) && std::isfinite(msg.orientation.x) &&
         std::isfinite(msg.orientation.y) && std::isfinite(msg.orientation.z);
}

bool TelemetryCache::is_finite_vector3(double x, double y, double z)
{
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

bool TelemetryCache::in_range(double val, double min, double max)
{
  return val >= min && val <= max;
}

// ── IMU ──

bool TelemetryCache::update_imu(const sensor_msgs::msg::Imu & msg)
{
  // Check orientation is finite
  if (!is_finite_quaternion(msg)) {
    return false;
  }
  // Check angular velocity finite and within reasonable range (|ω| < 50 rad/s)
  if (!is_finite_vector3(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)) {
    return false;
  }
  const double ang_mag = std::sqrt(
    msg.angular_velocity.x * msg.angular_velocity.x +
    msg.angular_velocity.y * msg.angular_velocity.y +
    msg.angular_velocity.z * msg.angular_velocity.z);
  if (ang_mag > 50.0) return false;

  // Check linear acceleration finite and within reasonable range (|a| < 200 m/s²)
  if (!is_finite_vector3(msg.linear_acceleration.x, msg.linear_acceleration.y,
                          msg.linear_acceleration.z)) {
    return false;
  }
  const double acc_mag = std::sqrt(
    msg.linear_acceleration.x * msg.linear_acceleration.x +
    msg.linear_acceleration.y * msg.linear_acceleration.y +
    msg.linear_acceleration.z * msg.linear_acceleration.z);
  if (acc_mag > 200.0) return false;

  std::lock_guard<std::mutex> lock(mutex_);
  imu_ = msg;
  has_imu_ = true;
  last_imu_time_ = steady_clock_.now();
  return true;
}

sensor_msgs::msg::Imu TelemetryCache::get_imu() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return imu_;
}

bool TelemetryCache::has_valid_imu() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return has_imu_;
}

double TelemetryCache::seconds_since_last_imu() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_imu_) return std::numeric_limits<double>::infinity();
  return (steady_clock_.now() - last_imu_time_).seconds();
}

// ── GPS Fix ──

bool TelemetryCache::update_gps_fix(const sensor_msgs::msg::NavSatFix & msg)
{
  // Check latitude/longitude range
  if (!in_range(msg.latitude, -90.0, 90.0)) return false;
  if (!in_range(msg.longitude, -180.0, 180.0)) return false;
  // Altitude reasonable (ocean trenches to LEO satellites: -12000 to 50000 m)
  if (!std::isfinite(msg.altitude)) return false;
  if (msg.altitude < -12000.0 || msg.altitude > 50000.0) return false;

  std::lock_guard<std::mutex> lock(mutex_);
  gps_fix_ = msg;
  has_gps_fix_ = true;
  last_gps_fix_time_ = steady_clock_.now();
  return true;
}

sensor_msgs::msg::NavSatFix TelemetryCache::get_gps_fix() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return gps_fix_;
}

bool TelemetryCache::has_valid_gps_fix() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return has_gps_fix_;
}

double TelemetryCache::seconds_since_last_gps_fix() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_gps_fix_) return std::numeric_limits<double>::infinity();
  return (steady_clock_.now() - last_gps_fix_time_).seconds();
}

// ── Odometry ──

bool TelemetryCache::update_odometry(const nav_msgs::msg::Odometry & msg)
{
  // Check position finite and within reasonable range (1e7 m = ~Earth scale)
  if (!is_finite_vector3(msg.pose.pose.position.x, msg.pose.pose.position.y,
                          msg.pose.pose.position.z)) return false;
  const double pos_mag = std::sqrt(
    msg.pose.pose.position.x * msg.pose.pose.position.x +
    msg.pose.pose.position.y * msg.pose.pose.position.y +
    msg.pose.pose.position.z * msg.pose.pose.position.z);
  if (pos_mag > 1e7) return false;

  // Check velocity finite and within reasonable range (< 1000 m/s)
  if (!is_finite_vector3(msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                          msg.twist.twist.linear.z)) return false;
  const double vel_mag = std::sqrt(
    msg.twist.twist.linear.x * msg.twist.twist.linear.x +
    msg.twist.twist.linear.y * msg.twist.twist.linear.y +
    msg.twist.twist.linear.z * msg.twist.twist.linear.z);
  if (vel_mag > 1000.0) return false;

  // Orientation
  if (!std::isfinite(msg.pose.pose.orientation.w) || !std::isfinite(msg.pose.pose.orientation.x) ||
      !std::isfinite(msg.pose.pose.orientation.y) || !std::isfinite(msg.pose.pose.orientation.z))
    return false;

  std::lock_guard<std::mutex> lock(mutex_);
  odometry_ = msg;
  has_odometry_ = true;
  last_odometry_time_ = steady_clock_.now();
  return true;
}

nav_msgs::msg::Odometry TelemetryCache::get_odometry() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return odometry_;
}

bool TelemetryCache::has_valid_odometry() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return has_odometry_;
}

double TelemetryCache::seconds_since_last_odometry() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_odometry_) return std::numeric_limits<double>::infinity();
  return (steady_clock_.now() - last_odometry_time_).seconds();
}

// ── Battery ──

bool TelemetryCache::update_battery(const sensor_msgs::msg::BatteryState & msg)
{
  // Voltage 0-60V (anything above is unreasonable for a drone)
  if (!std::isfinite(msg.voltage) || msg.voltage < 0.0 || msg.voltage > 60.0) return false;
  // Percentage 0-1 (really -1 to 1 to allow "unknown" sentinel of -1 or NaN)
  if (std::isfinite(msg.percentage) && (msg.percentage < -0.01 || msg.percentage > 1.01)) {
    // percentage is outside valid range and not a known sentinel
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  battery_ = msg;
  has_battery_ = true;
  last_battery_time_ = steady_clock_.now();
  return true;
}

sensor_msgs::msg::BatteryState TelemetryCache::get_battery() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return battery_;
}

bool TelemetryCache::has_valid_battery() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return has_battery_;
}

double TelemetryCache::seconds_since_last_battery() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_battery_) return std::numeric_limits<double>::infinity();
  return (steady_clock_.now() - last_battery_time_).seconds();
}

// ── VehicleState ──

bool TelemetryCache::update_vehicle_state(const drone_interfaces::msg::VehicleState & msg)
{
  // Check timestamp regression (> 10s jump backwards is suspicious)
  const auto stamp = msg.header.stamp;
  const rclcpp::Time current_stamp(stamp.sec, stamp.nanosec, RCL_ROS_TIME);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_vehicle_state_) {
      const double dt = (current_stamp - prev_vehicle_state_stamp_).seconds();
      // Only reject if timestamp regressed more than 30s (genuine PX4 restart).
      // Small regressions may occur with use_sim_time clock alignment.
      if (dt < -30.0) {
        return false;
      }
    }
    prev_vehicle_state_stamp_ = current_stamp;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  vehicle_state_ = msg;
  has_vehicle_state_ = true;
  last_vehicle_state_time_ = steady_clock_.now();
  return true;
}

drone_interfaces::msg::VehicleState TelemetryCache::get_vehicle_state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return vehicle_state_;
}

bool TelemetryCache::has_valid_vehicle_state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return has_vehicle_state_;
}

double TelemetryCache::seconds_since_last_vehicle_state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_vehicle_state_) return std::numeric_limits<double>::infinity();
  return (steady_clock_.now() - last_vehicle_state_time_).seconds();
}

}  // namespace drone::telemetry
