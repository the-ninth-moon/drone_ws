#include "drone_control/takeoff_action_server.hpp"
#include "drone_control/fcu_command_client.hpp"
#include "drone_control/unified_result.hpp"

namespace drone::control
{

TakeoffActionServer::TakeoffActionServer(
  rclcpp::Node & node, std::shared_ptr<CommandArbiter> arbiter,
  std::shared_ptr<FlightStateMachine> fsm, std::shared_ptr<SafetyGuard> safety,
  std::shared_ptr<FcuCommandClient> fcu)
  : node_(node), arbiter_(std::move(arbiter)), fsm_(std::move(fsm)),
    safety_(std::move(safety)), fcu_(std::move(fcu))
{
  constexpr auto tolerance_param = "takeoff.altitude_tolerance_m";
  constexpr auto stabilize_param = "takeoff.stabilize_time_s";
  if (!node_.has_parameter(tolerance_param)) {
    node_.declare_parameter<double>(tolerance_param, altitude_tolerance_m_);
  }
  if (!node_.has_parameter(stabilize_param)) {
    node_.declare_parameter<double>(stabilize_param, stabilize_time_s_);
  }
  altitude_tolerance_m_ = static_cast<float>(
    node_.get_parameter(tolerance_param).as_double());
  stabilize_time_s_ = static_cast<float>(
    node_.get_parameter(stabilize_param).as_double());

  using namespace std::placeholders;
  server_ = rclcpp_action::create_server<Takeoff>(
    node_.get_node_base_interface(), node_.get_node_clock_interface(),
    node_.get_node_logging_interface(), node_.get_node_waitables_interface(),
    "/drone/control/takeoff",
    std::bind(&TakeoffActionServer::handle_goal, this, _1, _2),
    std::bind(&TakeoffActionServer::handle_cancel, this, _1),
    std::bind(&TakeoffActionServer::handle_accepted, this, _1));
}

rclcpp_action::GoalResponse TakeoffActionServer::handle_goal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Takeoff::Goal>)
{
  if (goal_active_) return rclcpp_action::GoalResponse::REJECT;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TakeoffActionServer::handle_cancel(
  std::shared_ptr<GoalHandleTakeoff>)
{
  RCLCPP_INFO(node_.get_logger(), "Takeoff cancelled — switching to HOLD");
  fsm_->process(FlightStateMachine::Event::FAILSAFE_DETECTED);
  return rclcpp_action::CancelResponse::ACCEPT;
}

void TakeoffActionServer::handle_accepted(
  std::shared_ptr<GoalHandleTakeoff> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(node_.get_logger(), "Takeoff goal accepted: altitude=%.1f", goal->target_altitude);

  // Validate lease
  if (!arbiter_->is_current_lease(goal->lease_id)) {
    auto result = std::make_shared<Takeoff::Result>();
    result->success = false;
    result->reason = result_code_to_string(ResultCode::REJECTED_NO_CONTROL_LEASE);
    goal_handle->succeed(result);
    return;
  }

  // Store the goal first. The next telemetry update performs the safety check
  // before a command can reach PX4.
  std::lock_guard<std::mutex> lock(mutex_);
  active_goal_ = goal_handle;
  start_time_ = node_.now();
  target_altitude_ = goal->target_altitude;
  goal_active_ = true;
  command_sent_ = false;
  altitude_reached_ = false;
  stable_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void TakeoffActionServer::update(
  const TelemetrySnapshot & telemetry, float current_altitude)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!goal_active_ || !active_goal_) return;

  auto goal_handle = active_goal_;
  auto feedback = std::make_shared<Takeoff::Feedback>();
  auto result = std::make_shared<Takeoff::Result>();

  // Check cancellation
  if (goal_handle->is_canceling()) {
    fcu_->set_mode("HOLD", std::chrono::seconds(5));
    result->success = false;
    result->reason = "Cancelled";
    goal_handle->canceled(result);
    goal_active_ = false;
    active_goal_.reset();
    return;
  }

  // Check timeout
  double elapsed = (node_.now() - start_time_).seconds();
  auto goal = goal_handle->get_goal();
  if (goal->timeout.sec > 0 && elapsed > goal->timeout.sec) {
    if (telemetry.armed && !telemetry.landed) {
      // The vehicle is airborne even though it did not reach the requested
      // altitude; retain a controllable FLYING state so landing remains valid.
      fsm_->process(FlightStateMachine::Event::TAKEOFF_CONFIRMED);
    }
    result->success = false;
    result->reason = "Takeoff timeout (" + std::to_string(elapsed) + "s)";
    goal_handle->abort(result);
    goal_active_ = false;
    active_goal_.reset();
    return;
  }

  // Check PX4 disconnect
  if (!telemetry.connected) {
    result->success = false;
    result->reason = "PX4 disconnected during takeoff";
    goal_handle->abort(result);
    goal_active_ = false;
    active_goal_.reset();
    return;
  }

  if (!command_sent_) {
    const auto safety_result = safety_->can_takeoff(
      *fsm_, telemetry, goal->target_altitude, 0.5f, 20.0f);
    if (safety_result != ResultCode::SUCCESS) {
      result->success = false;
      result->reason = result_code_to_string(safety_result);
      goal_handle->abort(result);
      goal_active_ = false;
      active_goal_.reset();
      return;
    }
    fsm_->process(FlightStateMachine::Event::TAKEOFF_SENT);
    auto [accepted, reason] = fcu_->takeoff(goal->target_altitude, std::chrono::seconds(10));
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

  // Check altitude achieved
  if (!altitude_reached_ &&
      std::abs(current_altitude - target_altitude_) <= altitude_tolerance_m_) {
    if (stable_since_.nanoseconds() == 0) {
      stable_since_ = node_.now();
    }
    if ((node_.now() - stable_since_).seconds() >= stabilize_time_s_) {
      altitude_reached_ = true;
    }
  } else if (std::abs(current_altitude - target_altitude_) > altitude_tolerance_m_) {
    stable_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);  // reset
  }

  // Check success: airborne + altitude stable
  if (altitude_reached_ && telemetry.armed && !telemetry.landed) {
    fsm_->process(FlightStateMachine::Event::TAKEOFF_CONFIRMED);
    result->success = true;
    result->reason = "Takeoff complete";
    goal_handle->succeed(result);
    goal_active_ = false;
    active_goal_.reset();
    return;
  }

  // Publish feedback
  feedback->current_altitude = current_altitude;
  feedback->phase = altitude_reached_ ? "STABILIZING" : "CLIMBING";
  goal_handle->publish_feedback(feedback);
}

}  // namespace drone::control
