#include "drone_px4_gateway/vehicle_command_sender.hpp"
#include "drone_px4_gateway/px4_topic_names.hpp"
#include <limits>

namespace drone::px4_gateway
{

VehicleCommandSender::VehicleCommandSender(rclcpp::Node & node)
  : node_(node)
{
  pub_ = node_.create_publisher<px4_msgs::msg::VehicleCommand>(
    "/fmu/in/vehicle_command",
    rclcpp::QoS(1).best_effort().transient_local());
}

px4_msgs::msg::VehicleCommand VehicleCommandSender::make_command(uint32_t command_id)
{
  px4_msgs::msg::VehicleCommand cmd;
  // PX4 input messages use microseconds since PX4 boot, not ROS time. In
  // simulation, /clock and PX4 boot time intentionally have different epochs.
  cmd.timestamp = px4_timestamp_us_.fetch_add(1, std::memory_order_relaxed);
  cmd.command = command_id;
  cmd.target_system = 1;
  cmd.target_component = 1;
  cmd.source_system = 255;
  cmd.source_component = 0;
  cmd.from_external = true;
  cmd.confirmation = 0;
  return cmd;
}

void VehicleCommandSender::update_px4_timestamp(uint64_t timestamp_us)
{
  px4_timestamp_us_.store(timestamp_us, std::memory_order_relaxed);
}

uint16_t VehicleCommandSender::send_vehicle_command(
  const px4_msgs::msg::VehicleCommand & cmd)
{
  auto c = cmd;
  c.confirmation = next_confirmation_.fetch_add(1, std::memory_order_relaxed);
  pub_->publish(c);
  total_sent_.fetch_add(1, std::memory_order_relaxed);
  return c.confirmation;
}

uint16_t VehicleCommandSender::send_arm(bool arm, bool force)
{
  auto cmd = make_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM);
  cmd.param1 = arm ? 1.0f : 0.0f;
  cmd.param2 = force ? 21196.0f : 0.0f;
  return send_vehicle_command(cmd);
}

uint16_t VehicleCommandSender::send_set_mode(uint8_t main_mode, uint8_t sub_mode)
{
  auto cmd = make_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
  cmd.param1 = 1.0f;  // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
  cmd.param2 = static_cast<float>(main_mode);
  cmd.param3 = static_cast<float>(sub_mode);
  return send_vehicle_command(cmd);
}

uint16_t VehicleCommandSender::send_rtl()
{
  auto cmd = make_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH);
  return send_vehicle_command(cmd);
}

uint16_t VehicleCommandSender::send_takeoff(float altitude_m)
{
  auto cmd = make_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_TAKEOFF);
  // NaN = "use default/current": param1=pitch, param4=yaw, param5/6=lat/lon.
  // Passing 0.0 for latitude/longitude means the real coordinate (0, 0).
  cmd.param1 = std::numeric_limits<float>::quiet_NaN();
  cmd.param4 = std::numeric_limits<float>::quiet_NaN();
  cmd.param5 = std::numeric_limits<double>::quiet_NaN();
  cmd.param6 = std::numeric_limits<double>::quiet_NaN();
  cmd.param7 = altitude_m;
  return send_vehicle_command(cmd);
}

uint16_t VehicleCommandSender::send_land()
{
  auto cmd = make_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
  return send_vehicle_command(cmd);
}

}  // namespace drone::px4_gateway
