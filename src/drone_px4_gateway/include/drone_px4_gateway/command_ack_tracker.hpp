#ifndef DRONE_PX4_GATEWAY__COMMAND_ACK_TRACKER_HPP_
#define DRONE_PX4_GATEWAY__COMMAND_ACK_TRACKER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <map>
#include <mutex>
#include <string>

namespace drone::px4_gateway
{

/// Result of waiting for a command acknowledgment.
struct AckResult
{
  enum Code { SUCCESS = 0, DENIED = 1, TIMEOUT = 2, UNKNOWN = 3 };
  Code code = UNKNOWN;
  uint8_t raw_result = 0xFF;
  std::string message;
};

/**
 * @brief Tracks pending PX4 commands and matches incoming VehicleCommandAck.
 *
 * PX4 ACKs only contain the command ID (no transaction ID), so we match
 * by command type. Only one pending command per type at a time.
 */
class CommandAckTracker
{
public:
  explicit CommandAckTracker(rclcpp::Node & node);

  /// Register a pending command. Call before sending.
  void register_pending(uint32_t command_id, int timeout_ms);

  /// Wait for ACK matching this command_id. Returns after ACK or timeout.
  AckResult wait_for_ack(uint32_t command_id);

  /// Callback for incoming VehicleCommandAck.
  void on_ack(const px4_msgs::msg::VehicleCommandAck & ack);

  /// Clean up timed-out entries periodically.
  void check_timeouts();

  /// Clear all pending entries (called on PX4 restart).
  void reset();

private:
  struct Pending
  {
    rclcpp::Time sent_at;
    int timeout_ms;
    AckResult result;
    bool completed = false;
    std::condition_variable cv;
    std::mutex cv_mutex;
  };

  rclcpp::Node & node_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  std::mutex mutex_;
  std::map<uint32_t, std::shared_ptr<Pending>> pending_;
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__COMMAND_ACK_TRACKER_HPP_
