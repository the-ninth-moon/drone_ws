#include "drone_control/land_action_server.hpp"
#include "drone_control/fcu_command_client.hpp"
#include "drone_control/unified_result.hpp"
#include <drone_interfaces/msg/vehicle_state.hpp>

namespace drone::control
{

LandActionServer::LandActionServer(
  rclcpp::Node & node, std::shared_ptr<CommandArbiter> arbiter,
  std::shared_ptr<FlightStateMachine> fsm, std::shared_ptr<SafetyGuard> safety,
  std::shared_ptr<FcuCommandClient> fcu)
  : node_(node), arbiter_(std::move(arbiter)), fsm_(std::move(fsm)),
    safety_(std::move(safety)), fcu_(std::move(fcu))
{
  using namespace std::placeholders;
  server_ = rclcpp_action::create_server<Land>(
    node_.get_node_base_interface(), node_.get_node_clock_interface(),
    node_.get_node_logging_interface(), node_.get_node_waitables_interface(),
    "/drone/control/land",
    std::bind(&LandActionServer::handle_goal, this, _1, _2),
    std::bind(&LandActionServer::handle_cancel, this, _1),
    std::bind(&LandActionServer::handle_accepted, this, _1));
}

rclcpp_action::GoalResponse LandActionServer::handle_goal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Land::Goal>)
{
  if (goal_active_) return rclcpp_action::GoalResponse::REJECT;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse LandActionServer::handle_cancel(
  std::shared_ptr<GoalHandleLand>)
{
  RCLCPP_INFO(node_.get_logger(), "Land cancelled");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void LandActionServer::handle_accepted(
  std::shared_ptr<GoalHandleLand> goal_handle)
{
  const auto goal = goal_handle->get_goal();

  if (!arbiter_->is_current_lease(goal->lease_id)) {
    auto result = std::make_shared<Land::Result>();
    result->success = false;
    result->reason = result_code_to_string(ResultCode::REJECTED_NO_CONTROL_LEASE);
    goal_handle->abort(result);
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  active_goal_ = goal_handle;
  start_time_ = node_.now();
  goal_active_ = true;
  command_sent_ = false;
}

void LandActionServer::update(
  const TelemetrySnapshot & telemetry, float current_altitude)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!goal_active_ || !active_goal_) return;

  auto goal_handle = active_goal_;
  auto feedback = std::make_shared<Land::Feedback>();
  auto result = std::make_shared<Land::Result>();

  if (!command_sent_) {
    const auto safety_result = safety_->can_land(*fsm_, telemetry);
    if (safety_result != ResultCode::SUCCESS) {
      result->success = false;
      result->reason = result_code_to_string(safety_result);
      goal_handle->abort(result);
      goal_active_ = false;
      active_goal_.reset();
      return;
    }
    fsm_->process(FlightStateMachine::Event::LAND_SENT);
    auto [accepted, reason] = fcu_->land(std::chrono::seconds(10));
    if (!accepted) {
      result->success = false;
      result->reason = reason;
      goal_handle->abort(result);
      goal_active_ = false;
      active_goal_.reset();
      return;
    }
    command_sent_ = true;
  }

  if (goal_handle->is_canceling()) {
    result->success = false;
    result->reason = "Cancelled";
    goal_handle->canceled(result);
    goal_active_ = false; active_goal_.reset();
    return;
  }

  // Check timeout
  double elapsed = (node_.now() - start_time_).seconds();
  auto goal = goal_handle->get_goal();
  if (goal->timeout.sec > 0 && elapsed > goal->timeout.sec) {
    result->success = false;
    result->reason = "Land timeout";
    goal_handle->abort(result);
    goal_active_ = false; active_goal_.reset();
    return;
  }

  // Success = PX4 landed detection (NOT "nav_state == LAND")
  if (telemetry.landed && telemetry.connected) {
    fsm_->process(FlightStateMachine::Event::LAND_CONFIRMED);
    result->success = true;
    result->reason = "Landing confirmed by PX4 land detector";
    goal_handle->succeed(result);
    goal_active_ = false; active_goal_.reset();
    return;
  }

  // PX4 disconnect
  if (!telemetry.connected) {
    result->success = false;
    result->reason = "PX4 disconnected";
    goal_handle->abort(result);
    goal_active_ = false; active_goal_.reset();
    return;
  }

  feedback->current_altitude = current_altitude;
  feedback->landed_state = telemetry.landed ?
    drone_interfaces::msg::VehicleState::LANDED_ON_GROUND :
    drone_interfaces::msg::VehicleState::LANDED_IN_AIR;
  goal_handle->publish_feedback(feedback);
}

}  // namespace drone::control
