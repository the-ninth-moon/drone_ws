#include "drone_px4_gateway/timestamp_converter.hpp"

#include <stdexcept>

namespace drone::px4_gateway
{

TimestampConverter::TimestampConverter(rclcpp::Node * node)
  : node_(node)
{
  if (!node_) {
    throw std::invalid_argument("TimestampConverter: node pointer must not be null");
  }
}

builtin_interfaces::msg::Time TimestampConverter::px4_to_ros_time(uint64_t px4_timestamp_us)
{
  // Check for restart before processing (large timestamp regression)
  const bool restart_detected = detect_restart(px4_timestamp_us);

  if (!initialized_ || restart_detected) {
    // Establish epoch offset: ROS_now - PX4_boot_now
    const auto ros_now = node_->get_clock()->now();
    epoch_offset_ns_ = static_cast<int64_t>(ros_now.nanoseconds()) -
                       static_cast<int64_t>(px4_timestamp_us) * 1000;
    initialized_ = true;
  }

  // Update tracking
  last_px4_timestamp_us_ = px4_timestamp_us;

  // Compute ROS time from PX4 timestamp + epoch offset
  const int64_t ros_time_ns = static_cast<int64_t>(px4_timestamp_us) * 1000 + epoch_offset_ns_;

  builtin_interfaces::msg::Time ros_time;
  ros_time.sec = static_cast<int32_t>(ros_time_ns / 1'000'000'000LL);
  ros_time.nanosec = static_cast<uint32_t>(ros_time_ns % 1'000'000'000LL);
  // ros_time_ns cannot be negative with current logic (epoch_offset locks to ROS now),
  // but if the clock jumps backward, clamp nanosec to valid range
  if (ros_time.sec < 0) {
    ros_time.sec = 0;
    ros_time.nanosec = 0;
  }

  last_ros_time_ = ros_time;
  return ros_time;
}

bool TimestampConverter::detect_restart(uint64_t px4_timestamp_us)
{
  if (!initialized_) {
    return false;
  }

  // If PX4 timestamp went backwards by more than threshold, treat as restart
  if (last_px4_timestamp_us_ > px4_timestamp_us &&
      (last_px4_timestamp_us_ - px4_timestamp_us) > restart_threshold_us_) {
    reset();
    return true;
  }

  return false;
}

void TimestampConverter::reset()
{
  initialized_ = false;
  last_px4_timestamp_us_ = 0;
  last_ros_time_ = builtin_interfaces::msg::Time();
  epoch_offset_ns_ = 0;
}

}  // namespace drone::px4_gateway
