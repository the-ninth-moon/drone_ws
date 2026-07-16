#ifndef DRONE_CONTROL__TAKEOFF_ACTION_SERVER_HPP_
#define DRONE_CONTROL__TAKEOFF_ACTION_SERVER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <drone_interfaces/action/takeoff.hpp>

#include <memory>
#include <mutex>

#include "drone_control/safety_guard.hpp"
#include "drone_control/flight_state_machine.hpp"
#include "drone_control/command_arbiter.hpp"

namespace drone::control
{

class FcuCommandClient;
using Takeoff = drone_interfaces::action::Takeoff;
using GoalHandleTakeoff = rclcpp_action::ServerGoalHandle<Takeoff>;

struct TakeoffCompletion
{
  enum Code { NOT_DONE, SUCCESS, FAILED, CANCELLED } code = NOT_DONE;
  std::string reason;
};

class TakeoffActionServer
{
public:
  TakeoffActionServer(rclcpp::Node & node,
                      std::shared_ptr<CommandArbiter> arbiter,
                      std::shared_ptr<FlightStateMachine> fsm,
                      std::shared_ptr<SafetyGuard> safety,
                      std::shared_ptr<FcuCommandClient> fcu);

  rclcpp_action::Server<Takeoff>::SharedPtr server() const { return server_; }

  /// Check completion: called periodically by ControlNode.
  void update(const TelemetrySnapshot & telemetry, float current_altitude);

private:
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &,
    std::shared_ptr<const Takeoff::Goal>);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandleTakeoff>);
  void handle_accepted(std::shared_ptr<GoalHandleTakeoff> goal_handle);

  rclcpp::Node & node_;
  std::shared_ptr<CommandArbiter> arbiter_;
  std::shared_ptr<FlightStateMachine> fsm_;
  std::shared_ptr<SafetyGuard> safety_;
  std::shared_ptr<FcuCommandClient> fcu_;
  rclcpp_action::Server<Takeoff>::SharedPtr server_;

  std::shared_ptr<GoalHandleTakeoff> active_goal_;
  rclcpp::Time start_time_;
  float target_altitude_{0.0f};
  bool goal_active_{false};
  bool command_sent_{false};
  bool altitude_reached_{false};
  rclcpp::Time stable_since_{0, 0, RCL_ROS_TIME};
  std::mutex mutex_;

  // PX4's default NAV_MC_ALT_RAD is 0.8 m. Use a slightly wider default so
  // completion agrees with the flight controller's own waypoint acceptance.
  float altitude_tolerance_m_{0.9f};
  // PX4 already applies NAV_MC_ALT_RAD before leaving takeoff mode. Additional
  // dwell is optional and disabled by default to avoid duplicating that check.
  float stabilize_time_s_{0.0f};
};

}  // namespace drone::control
#endif  // DRONE_CONTROL__TAKEOFF_ACTION_SERVER_HPP_
