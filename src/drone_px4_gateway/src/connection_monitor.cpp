#include "drone_px4_gateway/connection_monitor.hpp"
#include "drone_px4_gateway/px4_topic_names.hpp"

#include <cmath>
#include <string>

namespace drone::px4_gateway
{

using namespace topics;

ConnectionMonitor::ConnectionMonitor(rclcpp::Node & node)
  : node_(node)
  , steady_clock_(RCL_STEADY_TIME)
{
  // Declare parameters
  node_.declare_parameter("connection_timeout_s", 1.0);
  node_.declare_parameter("restart_threshold_us", 1'000'000);

  connection_timeout_s_ = node_.get_parameter("connection_timeout_s").as_double();
  restart_threshold_us_ = static_cast<uint64_t>(
    node_.get_parameter("restart_threshold_us").as_int());

  // Initialize per-topic timeouts
  // 250Hz topics
  topic_timeouts_[VEHICLE_ATTITUDE]        = FAST_TOPIC_TIMEOUT_S;
  topic_timeouts_[SENSOR_COMBINED]         = FAST_TOPIC_TIMEOUT_S;
  // 50Hz topics
  topic_timeouts_[VEHICLE_LOCAL_POSITION]  = MEDIUM_TOPIC_TIMEOUT_S;
  topic_timeouts_[VEHICLE_GLOBAL_POSITION] = MEDIUM_TOPIC_TIMEOUT_S;
  topic_timeouts_[VEHICLE_ODOMETRY]        = MEDIUM_TOPIC_TIMEOUT_S;
  // 5-10Hz topics
  topic_timeouts_[VEHICLE_STATUS]          = SLOW_TOPIC_TIMEOUT_S;
  topic_timeouts_[VEHICLE_GPS_POSITION]    = SLOW_TOPIC_TIMEOUT_S;
  topic_timeouts_[BATTERY_STATUS]          = SLOW_TOPIC_TIMEOUT_S;
  topic_timeouts_[VEHICLE_LAND_DETECTED]   = SLOW_TOPIC_TIMEOUT_S;
  // Event-driven (not in critical path)
  topic_timeouts_[VEHICLE_COMMAND_ACK]     = EVENT_TOPIC_TIMEOUT_S;
}

void ConnectionMonitor::record_arrival(const std::string & topic_name)
{
  last_arrival_[topic_name] = steady_clock_.now();
}

bool ConnectionMonitor::is_connected() const
{
  const auto now = steady_clock_.now();

  // Check all critical topics (everything except vehicle_command_ack)
  for (const auto & [topic, timeout] : topic_timeouts_) {
    if (topic == VEHICLE_COMMAND_ACK) continue;  // not critical

    auto it = last_arrival_.find(topic);
    if (it == last_arrival_.end()) {
      return false;  // never received
    }
    const double elapsed = (now - it->second).seconds();
    if (elapsed > timeout && elapsed > connection_timeout_s_) {
      // Use the larger of per-topic timeout and global timeout
      return false;
    }
  }

  return true;
}

bool ConnectionMonitor::check_restart(uint64_t px4_timestamp_us)
{
  if (!last_timestamp_valid_) {
    last_px4_timestamp_us_ = px4_timestamp_us;
    last_timestamp_valid_ = true;
    return false;
  }

  // Detect large timestamp regression
  if (px4_timestamp_us < last_px4_timestamp_us_ &&
      (last_px4_timestamp_us_ - px4_timestamp_us) > restart_threshold_us_) {
    RCLCPP_WARN(node_.get_logger(),
      "PX4 timestamp regression detected: %lu → %lu (delta: %lu us). Treating as PX4 restart.",
      last_px4_timestamp_us_, px4_timestamp_us,
      last_px4_timestamp_us_ - px4_timestamp_us);
    reset();
    return true;
  }

  last_px4_timestamp_us_ = px4_timestamp_us;
  return false;
}

void ConnectionMonitor::populate_vehicle_state(
  drone_interfaces::msg::VehicleState & state)
{
  state.connected = is_connected();
}

double ConnectionMonitor::seconds_since_last(const std::string & topic_name) const
{
  auto it = last_arrival_.find(topic_name);
  if (it == last_arrival_.end()) {
    return INFINITY;
  }
  return (steady_clock_.now() - it->second).seconds();
}

void ConnectionMonitor::reset()
{
  last_arrival_.clear();
  last_timestamp_valid_ = false;
  last_px4_timestamp_us_ = 0;
}

}  // namespace drone::px4_gateway
