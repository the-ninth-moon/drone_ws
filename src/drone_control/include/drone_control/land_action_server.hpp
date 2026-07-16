#ifndef DRONE_CONTROL__LAND_ACTION_SERVER_HPP_
#define DRONE_CONTROL__LAND_ACTION_SERVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <drone_interfaces/action/land.hpp>
#include <memory>
#include <mutex>
#include "drone_control/safety_guard.hpp"
#include "drone_control/flight_state_machine.hpp"
#include "drone_control/command_arbiter.hpp"

namespace drone::control
{

class FcuCommandClient;
using Land = drone_interfaces::action::Land;
using GoalHandleLand = rclcpp_action::ServerGoalHandle<Land>;

class LandActionServer
{
public:
  LandActionServer(rclcpp::Node & node,
                   std::shared_ptr<CommandArbiter> arbiter,
                   std::shared_ptr<FlightStateMachine> fsm,
                   std::shared_ptr<SafetyGuard> safety,
                   std::shared_ptr<FcuCommandClient> fcu);

  rclcpp_action::Server<Land>::SharedPtr server() const { return server_; }

  void update(const TelemetrySnapshot & telemetry, float current_altitude);

private:
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Land::Goal>);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandleLand>);
  void handle_accepted(std::shared_ptr<GoalHandleLand> goal_handle);

  rclcpp::Node & node_;
  std::shared_ptr<CommandArbiter> arbiter_;
  std::shared_ptr<FlightStateMachine> fsm_;
  std::shared_ptr<SafetyGuard> safety_;
  std::shared_ptr<FcuCommandClient> fcu_;
  rclcpp_action::Server<Land>::SharedPtr server_;

  std::shared_ptr<GoalHandleLand> active_goal_;
  rclcpp::Time start_time_;
  bool goal_active_{false};
  bool command_sent_{false};
  std::mutex mutex_;
};

}  // namespace drone::control
#endif  // DRONE_CONTROL__LAND_ACTION_SERVER_HPP_
