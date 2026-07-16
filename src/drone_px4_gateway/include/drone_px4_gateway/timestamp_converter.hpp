#ifndef DRONE_PX4_GATEWAY__TIMESTAMP_CONVERTER_HPP_
#define DRONE_PX4_GATEWAY__TIMESTAMP_CONVERTER_HPP_

#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cstdint>

namespace drone::px4_gateway
{

/**
 * @brief Converts PX4 microsecond timestamps to ROS builtin_interfaces::Time.
 *
 * PX4 messages carry a timestamp field (uint64_t, microseconds since PX4 boot).
 * This class establishes an epoch offset by comparing the first-seen PX4 timestamp
 * with the current ROS time, then uses that offset for all subsequent conversions.
 *
 * On PX4 restart, the PX4 timestamp will regress significantly. This class
 * detects such regressions and resets the offset automatically.
 *
 * Thread-safe: not intended for concurrent access from multiple threads.
 */
class TimestampConverter
{
public:
  /**
   * @brief Construct with a ROS node for clock access.
   * @param node Raw pointer to the rclcpp::Node (owned by the gateway node).
   */
  explicit TimestampConverter(rclcpp::Node * node);

  /**
   * @brief Convert a PX4 microsecond timestamp to ROS time.
   *
   * On first call, records the epoch offset. On subsequent calls,
   * uses the established offset. If a large regression is detected,
   * resets and re-establishes the offset.
   *
   * @param px4_timestamp_us PX4 timestamp in microseconds since PX4 boot.
   * @return ROS builtin_interfaces::Time.
   */
  builtin_interfaces::msg::Time px4_to_ros_time(uint64_t px4_timestamp_us);

  /**
   * @brief Detect a large timestamp regression indicative of a PX4 restart.
   *
   * If the new px4_timestamp_us is more than `restart_threshold_us` behind
   * the previous value, this is treated as a PX4 restart event.
   *
   * @param px4_timestamp_us Current PX4 timestamp (us).
   * @return true if a PX4 restart was detected (the internal state has been reset).
   */
  bool detect_restart(uint64_t px4_timestamp_us);

  /// @brief Reset the baseline offset. Used after PX4 restart.
  void reset();

  /// @brief Get the last converted ROS time (zero if never converted).
  builtin_interfaces::msg::Time last_ros_time() const { return last_ros_time_; }

  /// @brief Get the last raw PX4 timestamp seen (0 if never).
  uint64_t last_px4_timestamp_us() const { return last_px4_timestamp_us_; }

  /// @brief Configured restart detection threshold in microseconds (default 1,000,000 us = 1 s).
  void set_restart_threshold_us(uint64_t threshold_us) { restart_threshold_us_ = threshold_us; }

  /// @brief Whether the converter has been initialized (has seen at least one timestamp).
  bool is_initialized() const { return initialized_; }

private:
  rclcpp::Node * node_;
  uint64_t last_px4_timestamp_us_{0};
  builtin_interfaces::msg::Time last_ros_time_;
  bool initialized_{false};

  // Epoch offset: ROS_epoch - PX4_boot_epoch, in nanoseconds
  int64_t epoch_offset_ns_{0};

  // Restart detection: if timestamp regresses more than this, treat as restart
  uint64_t restart_threshold_us_{1'000'000};  // 1 second
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__TIMESTAMP_CONVERTER_HPP_
