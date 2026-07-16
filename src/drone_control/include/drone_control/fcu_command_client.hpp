#ifndef DRONE_CONTROL__FCU_COMMAND_CLIENT_HPP_
#define DRONE_CONTROL__FCU_COMMAND_CLIENT_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/srv/fcu_arm.hpp>
#include <drone_interfaces/srv/fcu_land.hpp>
#include <drone_interfaces/srv/fcu_return_to_launch.hpp>
#include <drone_interfaces/srv/fcu_set_mode.hpp>
#include <drone_interfaces/srv/fcu_takeoff.hpp>

#include <string>

namespace drone::control
{

/**
 * @brief Async client for gateway internal FCU services.
 */
class FcuCommandClient
{
public:
  explicit FcuCommandClient(rclcpp::Node & node);

  /// Call arm service. Returns (success, reason).
  std::pair<bool, std::string> arm(bool arm, bool force, std::chrono::seconds timeout);

  /// Call set_mode service.
  std::pair<bool, std::string> set_mode(const std::string & mode, std::chrono::seconds timeout);

  /// Call RTL service.
  std::pair<bool, std::string> rtl(std::chrono::seconds timeout);

  /// Call takeoff service.
  std::pair<bool, std::string> takeoff(float altitude, std::chrono::seconds timeout);

  /// Call land service.
  std::pair<bool, std::string> land(std::chrono::seconds timeout);

private:
  rclcpp::Client<drone_interfaces::srv::FcuArm>::SharedPtr             arm_client_;
  rclcpp::Client<drone_interfaces::srv::FcuSetMode>::SharedPtr         mode_client_;
  rclcpp::Client<drone_interfaces::srv::FcuReturnToLaunch>::SharedPtr  rtl_client_;
  rclcpp::Client<drone_interfaces::srv::FcuTakeoff>::SharedPtr          takeoff_client_;
  rclcpp::Client<drone_interfaces::srv::FcuLand>::SharedPtr             land_client_;
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__FCU_COMMAND_CLIENT_HPP_
