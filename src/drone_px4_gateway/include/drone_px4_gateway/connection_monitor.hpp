#ifndef DRONE_PX4_GATEWAY__CONNECTION_MONITOR_HPP_
#define DRONE_PX4_GATEWAY__CONNECTION_MONITOR_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/vehicle_state.hpp>

#include <cstdint>
#include <string>
#include <unordered_map>

namespace drone::px4_gateway
{

/**
 * @brief Monitors PX4 connection health by tracking per-topic message freshness.
 *
 * Uses steady_clock for all freshness checks (immune to system time adjustments).
 * Connection is healthy when ALL critical topics have been updated within
 * their configured timeout windows.
 *
 * vehicle_command_ack is excluded from critical-topic checks because it is
 * event-driven (no continuous publication).
 */
class ConnectionMonitor
{
public:
  explicit ConnectionMonitor(rclcpp::Node & node);

  /// Record arrival of a message on a named topic.
  void record_arrival(const std::string & topic_name);

  /// Returns true if all critical topics are fresh.
  bool is_connected() const;

  /// Check for PX4 restart via timestamp regression.
  /// @return true if a restart event was detected (state has been reset).
  bool check_restart(uint64_t px4_timestamp_us);

  /// Populate connection fields in a VehicleState message.
  void populate_vehicle_state(drone_interfaces::msg::VehicleState & state);

  /// Seconds since last message on a given topic. Returns INFINITY if never received.
  double seconds_since_last(const std::string & topic_name) const;

  /// Reset all tracking state (on detected PX4 restart).
  void reset();

private:
  rclcpp::Node & node_;
  mutable rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  std::unordered_map<std::string, rclcpp::Time> last_arrival_;
  std::unordered_map<std::string, double> topic_timeouts_;

  double connection_timeout_s_{1.0};

  uint64_t last_px4_timestamp_us_{0};
  bool last_timestamp_valid_{false};
  uint64_t restart_threshold_us_{1'000'000};

  // Per-topic timeout thresholds (seconds)
  static constexpr double FAST_TOPIC_TIMEOUT_S   = 0.1;   // 250Hz topics
  static constexpr double MEDIUM_TOPIC_TIMEOUT_S = 0.5;   // 50Hz topics
  static constexpr double SLOW_TOPIC_TIMEOUT_S   = 1.5;   // 5-10Hz topics
  static constexpr double EVENT_TOPIC_TIMEOUT_S  = 30.0;  // event-driven (not critical)
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__CONNECTION_MONITOR_HPP_
