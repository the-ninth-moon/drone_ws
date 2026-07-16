#ifndef DRONE_TELEMETRY__DIAGNOSTICS_PUBLISHER_HPP_
#define DRONE_TELEMETRY__DIAGNOSTICS_PUBLISHER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <memory>
#include <string>

namespace drone::telemetry
{

// Forward declaration
class TelemetryCache;

/**
 * @brief Periodically publishes DiagnosticArray based on TelemetryCache freshness.
 *
 * Runs a 1 Hz timer. For each monitored topic, checks the time since last
 * valid message and assigns OK/WARN/ERROR/STALE levels.
 *
 * Current diagnostics (Phase 3):
 *   - px4_connection (via vehicle_state connected flag)
 *   - imu_freshness, gps_freshness, odometry_freshness
 *   - battery_health
 */
class DiagnosticsPublisher
{
public:
  /// @param node The ROS node (for timer and publisher creation).
  /// @param cache Shared telemetry cache (read-only access for freshness checks).
  DiagnosticsPublisher(rclcpp::Node & node, std::shared_ptr<TelemetryCache> cache);

private:
  void publish_diagnostics();

  rclcpp::Node & node_;
  std::shared_ptr<TelemetryCache> cache_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Per-topic staleness thresholds (seconds)
  double imu_stale_warn_{0.2};        // 250Hz → warn if missing for 200ms
  double gps_stale_warn_{2.0};        // 5Hz → warn if missing for 2s
  double odom_stale_warn_{0.5};       // 50Hz → warn if missing for 500ms
  double battery_stale_warn_{2.0};    // 5Hz
  double vehicle_state_stale_warn_{2.0}; // 10Hz → warn if missing for 2s
  double vehicle_state_stale_error_{15.0}; // 10Hz → error if missing for 15s

  /// Helper: create a DiagnosticStatus entry with level, name, and message.
  static diagnostic_msgs::msg::DiagnosticStatus make_status(
    int8_t level, const std::string & name, const std::string & message);
};

}  // namespace drone::telemetry

#endif  // DRONE_TELEMETRY__DIAGNOSTICS_PUBLISHER_HPP_
