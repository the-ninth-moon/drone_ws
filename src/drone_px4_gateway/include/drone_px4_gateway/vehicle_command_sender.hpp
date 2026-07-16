#ifndef DRONE_PX4_GATEWAY__VEHICLE_COMMAND_SENDER_HPP_
#define DRONE_PX4_GATEWAY__VEHICLE_COMMAND_SENDER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

#include <atomic>
#include <cstdint>
#include <string>

namespace drone::px4_gateway
{

/**
 * @brief Converts internal commands to PX4 VehicleCommand messages and publishes
 *        to /fmu/in/vehicle_command.
 *
 * Assigns monotonically increasing confirmation IDs for ACK matching.
 */
class VehicleCommandSender
{
public:
  explicit VehicleCommandSender(rclcpp::Node & node);

  /// @brief Send arm/disarm command. param1=1 for arm, 0 for disarm.
  /// @return confirmation ID for ACK matching.
  uint16_t send_arm(bool arm, bool force = false);

  /// @brief Send PX4 custom-mode change (MAV_CMD_DO_SET_MODE).
  uint16_t send_set_mode(uint8_t main_mode, uint8_t sub_mode = 0);

  /// @brief Send return-to-launch command.
  uint16_t send_rtl();

  /// @brief Send takeoff command. param7 = target altitude (m).
  uint16_t send_takeoff(float altitude_m);

  /// @brief Send land command.
  uint16_t send_land();

  /// @brief Generic: publish a VehicleCommand and return its confirmation ID.
  uint16_t send_vehicle_command(const px4_msgs::msg::VehicleCommand & cmd);

  /// @brief Total commands sent since construction.
  uint64_t total_sent() const { return total_sent_; }

  /// Update the PX4 boot-time timestamp from an fmu/out message.
  void update_px4_timestamp(uint64_t timestamp_us);

private:
  rclcpp::Node & node_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_;
  std::atomic<uint16_t> next_confirmation_{1};
  std::atomic<uint64_t> total_sent_{0};
  std::atomic<uint64_t> px4_timestamp_us_{0};

  /// Fill common header fields (target=1, source=255, from_external=true).
  px4_msgs::msg::VehicleCommand make_command(uint32_t command_id);
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__VEHICLE_COMMAND_SENDER_HPP_
