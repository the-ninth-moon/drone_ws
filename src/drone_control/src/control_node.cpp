#include "drone_control/control_node.hpp"
#include "drone_control/unified_result.hpp"

namespace drone::control
{

ControlNode::ControlNode(const rclcpp::NodeOptions & options)
  : Node("control_node", options)
{
}

void ControlNode::initialize()
{
  // Allocate shared-ownership core components
  arbiter_ = std::make_shared<CommandArbiter>();
  fsm_ = std::make_shared<FlightStateMachine>();
  safety_ = std::make_shared<SafetyGuard>();

  // Fcu client
  fcu_client_ = std::make_shared<FcuCommandClient>(*this);

  // Public service servers
  using srv_acquire = drone_interfaces::srv::AcquireControl;
  using srv_release = drone_interfaces::srv::ReleaseControl;
  using srv_arm_type = drone_interfaces::srv::Arm;
  using srv_mode_type = drone_interfaces::srv::SetFlightMode;
  using srv_rtl_type = drone_interfaces::srv::ReturnToLaunch;

  srv_acquire_ = create_service<srv_acquire>(
    "/drone/control/acquire_control",
    [this](const std::shared_ptr<srv_acquire::Request> r,
           std::shared_ptr<srv_acquire::Response> s) { on_acquire_control(r, s); });
  srv_release_ = create_service<srv_release>(
    "/drone/control/release_control",
    [this](const std::shared_ptr<srv_release::Request> r,
           std::shared_ptr<srv_release::Response> s) { on_release_control(r, s); });
  srv_arm_ = create_service<srv_arm_type>(
    "/drone/control/arm",
    [this](const std::shared_ptr<srv_arm_type::Request> r,
           std::shared_ptr<srv_arm_type::Response> s) { on_arm(r, s); });
  srv_mode_ = create_service<srv_mode_type>(
    "/drone/control/set_flight_mode",
    [this](const std::shared_ptr<srv_mode_type::Request> r,
           std::shared_ptr<srv_mode_type::Response> s) { on_set_flight_mode(r, s); });
  srv_rtl_ = create_service<srv_rtl_type>(
    "/drone/control/return_to_launch",
    [this](const std::shared_ptr<srv_rtl_type::Request> r,
           std::shared_ptr<srv_rtl_type::Response> s) { on_return_to_launch(r, s); });

  // Status publisher
  pub_status_ = create_publisher<drone_interfaces::msg::ControlStatus>(
    "/drone/control/status", rclcpp::QoS(1).reliable().transient_local());

  // Telemetry subscription
  sub_vehicle_state_ = create_subscription<drone_interfaces::msg::VehicleState>(
    "/drone/telemetry/vehicle_state", rclcpp::QoS(1).reliable().transient_local(),
    [this](drone_interfaces::msg::VehicleState::ConstSharedPtr m) { on_vehicle_state(m); });

  // Periodic status + expiry check
  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(200), [this]() { publish_status(); });

  // Phase 5: velocity command subscriber (BestEffort, per guide 6.3)
  sub_velocity_command_ = create_subscription<drone_interfaces::msg::VelocityCommand>(
    "/drone/control/velocity_command",
    rclcpp::QoS(1).best_effort(),
    [this](drone_interfaces::msg::VelocityCommand::ConstSharedPtr m) { on_velocity_command(m); });

  // Internal velocity setpoint publisher to gateway
  pub_velocity_setpoint_ = create_publisher<drone_interfaces::msg::VelocityCommand>(
    "/drone/internal/fcu/velocity_setpoint", rclcpp::QoS(1).best_effort());

  // Velocity watchdog: checks freshness at 10Hz, publishes zero when stale
  velocity_watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(50), [this]() { check_velocity_watchdog(); });

  // Phase 6: odometry for altitude feedback
  sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
    "/drone/telemetry/local_odometry", rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      current_altitude_ = static_cast<float>(m->pose.pose.position.z);
    });

  // Phase 6: action servers
  takeoff_server_ = std::make_unique<TakeoffActionServer>(
    *this, arbiter_, fsm_, safety_, fcu_client_);
  land_server_ = std::make_unique<LandActionServer>(
    *this, arbiter_, fsm_, safety_, fcu_client_);

  RCLCPP_INFO(get_logger(), "Control Node initialized. Services+Actions on /drone/control/");
}

// ── Telemetry ──

void ControlNode::sync_telemetry(const drone_interfaces::msg::VehicleState & vs)
{
  TelemetrySnapshot t;
  t.connected = vs.connected;
  t.armed = vs.armed;
  t.landed = (vs.landed_state == drone_interfaces::msg::VehicleState::LANDED_ON_GROUND);
  t.offboard = vs.offboard;
  t.failsafe = vs.failsafe;
  t.position_valid = vs.position_valid;
  t.gps_valid = vs.gps_valid;
  t.flight_mode = vs.flight_mode;

  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    latest_telemetry_ = t;
  }

  // Drive state machine
  if (t.connected) {
    fsm_->process(FlightStateMachine::Event::PX4_CONNECTED);
  } else {
    fsm_->process(FlightStateMachine::Event::PX4_DISCONNECTED);
    arbiter_->revoke_active("PX4 disconnected");
  }

  if (t.failsafe) {
    fsm_->process(FlightStateMachine::Event::FAILSAFE_DETECTED);
  }

  // Reconcile continuously from authoritative PX4 telemetry. Edge-only
  // detection can leave the FSM stuck in ARMING when PX4 arms and auto-disarms
  // between two received VehicleState samples.
  const auto control_state = fsm_->state();
  if (t.armed &&
      (control_state == FlightStateMachine::State::STANDBY ||
       control_state == FlightStateMachine::State::ARMING)) {
    fsm_->process(FlightStateMachine::Event::ARMED_CONFIRMED);
  } else if (!t.armed &&
             (control_state == FlightStateMachine::State::ARMING ||
              control_state == FlightStateMachine::State::ARMED ||
              control_state == FlightStateMachine::State::ENTERING_OFFBOARD ||
              control_state == FlightStateMachine::State::TAKING_OFF ||
              control_state == FlightStateMachine::State::FLYING ||
              control_state == FlightStateMachine::State::LANDING ||
              control_state == FlightStateMachine::State::RETURNING)) {
    fsm_->process(FlightStateMachine::Event::DISARM_CONFIRMED);
  }

  // Detect flight mode changes for offboard
  static std::string prev_mode;
  if (t.offboard && prev_mode != "OFFBOARD") {
    fsm_->process(FlightStateMachine::Event::OFFBOARD_ACTIVE);
  }
  prev_mode = t.flight_mode;
}

void ControlNode::on_vehicle_state(drone_interfaces::msg::VehicleState::ConstSharedPtr msg)
{
  sync_telemetry(*msg);
}

// ── Status publication ──

void ControlNode::publish_status()
{
  arbiter_->check_expiry();

  // Phase 6: update action servers
  TelemetrySnapshot t;
  float alt;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    t = latest_telemetry_;
    alt = current_altitude_;
  }
  takeoff_server_->update(t, alt);
  land_server_->update(t, alt);

  drone_interfaces::msg::ControlStatus status;
  status.header.stamp = now();

  auto lease = arbiter_->get_active_lease();
  status.has_active_lease = lease.is_active() && !lease.is_expired(CommandArbiter::Clock::now());
  if (status.has_active_lease) {
    status.active_requester = lease.requester();
    status.active_priority = lease.priority();
    auto exp = lease.expires_at();
    auto now_tp = CommandArbiter::Clock::now();
    auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(exp - now_tp);
    status.lease_expires_at.sec = static_cast<int32_t>(remaining.count() / 1'000'000'000LL);
    status.lease_expires_at.nanosec = static_cast<uint32_t>(remaining.count() % 1'000'000'000LL);
  }
  status.velocity_input_fresh = false;
  status.velocity_watchdog_active = false;
  status.control_state = fsm_->state_name();

  pub_status_->publish(std::move(status));
}

// ── Acquire/Release ──

void ControlNode::on_acquire_control(
  const std::shared_ptr<drone_interfaces::srv::AcquireControl::Request> req,
  std::shared_ptr<drone_interfaces::srv::AcquireControl::Response> res)
{
  using namespace std::chrono;
  auto dur = duration_cast<milliseconds>(
    seconds(req->requested_duration.sec) + nanoseconds(req->requested_duration.nanosec));

  auto result = arbiter_->acquire(req->requester, req->priority, dur);
  res->granted = result.granted;
  res->lease_id = result.lease_id;
  res->reason = result.reason;

  auto exp = result.expires_at;
  auto now = CommandArbiter::Clock::now();
  auto remaining = duration_cast<nanoseconds>(exp - now);
  res->expires_at.sec = static_cast<int32_t>(remaining.count() / 1'000'000'000LL);
  res->expires_at.nanosec = static_cast<uint32_t>(remaining.count() % 1'000'000'000LL);

  RCLCPP_INFO(get_logger(), "AcquireControl: requester=%s pri=%u granted=%d",
    req->requester.c_str(), req->priority, res->granted);
}

void ControlNode::on_release_control(
  const std::shared_ptr<drone_interfaces::srv::ReleaseControl::Request> req,
  std::shared_ptr<drone_interfaces::srv::ReleaseControl::Response> res)
{
  auto result = arbiter_->release(req->lease_id);
  res->released = result.released;
  res->reason = result.reason;
}

// ── Arm ──

void ControlNode::on_arm(
  const std::shared_ptr<drone_interfaces::srv::Arm::Request> req,
  std::shared_ptr<drone_interfaces::srv::Arm::Response> res)
{
  if (req->force) {
    res->success = false;
    res->reason = result_code_to_string(ResultCode::REJECTED_SAFETY_CHECK);
    return;
  }

  // 1. Verify lease
  if (!arbiter_->is_current_lease(req->lease_id)) {
    res->success = false;
    res->reason = result_code_to_string(ResultCode::REJECTED_NO_CONTROL_LEASE);
    return;
  }

  // 2. Safety check
  TelemetrySnapshot t;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    t = latest_telemetry_;
  }

  // Arm/disarm are idempotent public operations. PX4 commonly auto-disarms
  // after landing, so a subsequent explicit disarm should still succeed.
  if (req->arm && t.armed) {
    res->success = true;
    res->reason = "Already armed";
    return;
  }
  if (!req->arm && !t.armed) {
    res->success = true;
    res->reason = "Already disarmed";
    return;
  }

  ResultCode safety_result;
  if (req->arm) {
    safety_result = safety_->can_arm(*fsm_, t);
  } else {
    safety_result = safety_->can_disarm(*fsm_, t, req->force);
  }

  if (safety_result != ResultCode::SUCCESS) {
    res->success = false;
    res->reason = result_code_to_string(safety_result);
    return;
  }

  // 3. Send command via FCU
  fsm_->process(req->arm ? FlightStateMachine::Event::ARM_SENT
                        : FlightStateMachine::Event::DISARM_CONFIRMED);
  auto [success, reason] = fcu_client_->arm(req->arm, req->force, std::chrono::seconds(5));
  res->success = success;
  res->reason = reason;
}

// ── Mode ──

void ControlNode::on_set_flight_mode(
  const std::shared_ptr<drone_interfaces::srv::SetFlightMode::Request> req,
  std::shared_ptr<drone_interfaces::srv::SetFlightMode::Response> res)
{
  if (!arbiter_->is_current_lease(req->lease_id)) {
    res->success = false;
    res->reason = result_code_to_string(ResultCode::REJECTED_NO_CONTROL_LEASE);
    return;
  }

  TelemetrySnapshot t;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    t = latest_telemetry_;
  }

  auto safety_result = safety_->can_change_mode(*fsm_, t, req->mode);
  if (safety_result != ResultCode::SUCCESS) {
    res->success = false;
    res->reason = result_code_to_string(safety_result);
    return;
  }

  auto [success, reason] = fcu_client_->set_mode(req->mode, std::chrono::seconds(5));
  if (success && req->mode == "EXTERNAL_CONTROL") {
    fsm_->process(FlightStateMachine::Event::OFFBOARD_ENTERING);
  }
  res->success = success;
  res->reason = reason;
}

// ── RTL ──

void ControlNode::on_return_to_launch(
  const std::shared_ptr<drone_interfaces::srv::ReturnToLaunch::Request> req,
  std::shared_ptr<drone_interfaces::srv::ReturnToLaunch::Response> res)
{
  if (!arbiter_->is_current_lease(req->lease_id)) {
    res->accepted = false;
    res->reason = result_code_to_string(ResultCode::REJECTED_NO_CONTROL_LEASE);
    return;
  }

  TelemetrySnapshot t;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    t = latest_telemetry_;
  }

  auto safety_result = safety_->can_rtl(*fsm_, t);
  if (safety_result != ResultCode::SUCCESS) {
    res->accepted = false;
    res->reason = result_code_to_string(safety_result);
    return;
  }

  fsm_->process(FlightStateMachine::Event::RTL_SENT);
  auto [success, reason] = fcu_client_->rtl(std::chrono::seconds(10));
  res->accepted = success;
  res->reason = reason;
}

// ── Phase 5: Velocity command ──

void ControlNode::on_velocity_command(
  drone_interfaces::msg::VelocityCommand::ConstSharedPtr msg)
{
  // 1. Verify lease
  if (!arbiter_->is_current_lease(msg->lease_id)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "VelocityCommand rejected: invalid lease %s", msg->lease_id.c_str());
    return;
  }

  // 2. Safety check
  TelemetrySnapshot t;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    t = latest_telemetry_;
  }
  auto safety_result = safety_->can_velocity_control(*fsm_, t, false);
  if (safety_result != ResultCode::SUCCESS) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "VelocityCommand rejected: %s", result_code_to_string(safety_result));
    return;
  }

  // 3. Validate via VelocityController
  int64_t stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1'000'000'000LL +
                     msg->header.stamp.nanosec;
  int64_t valid_for_ns = static_cast<int64_t>(msg->valid_for.sec) * 1'000'000'000LL +
                         msg->valid_for.nanosec;
  int64_t now_ns = static_cast<int64_t>(now().nanoseconds());

  auto result = velocity_ctrl_.update(
    msg->lease_id, msg->sequence,
    static_cast<float>(msg->twist.linear.x),
    static_cast<float>(msg->twist.linear.y),
    static_cast<float>(msg->twist.linear.z),
    static_cast<float>(msg->twist.angular.z),
    msg->header.frame_id,
    stamp_ns, valid_for_ns, now_ns);

  if (!result.accepted) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "VelocityCommand rejected: %s", result.reason.c_str());
    return;
  }

  // 4. Forward to gateway via internal topic
  pub_velocity_setpoint_->publish(*msg);
}

void ControlNode::check_velocity_watchdog()
{
  int64_t now_ns = static_cast<int64_t>(now().nanoseconds());

  if (!velocity_ctrl_.is_fresh(now_ns)) {
    // Publish zero velocity when stale
    if (velocity_ctrl_.get_setpoint().valid) {
      auto zero = std::make_unique<drone_interfaces::msg::VelocityCommand>();
      zero->header.stamp = now();
      zero->header.frame_id = "odom";
      zero->twist.linear.x = 0.0;
      zero->twist.linear.y = 0.0;
      zero->twist.linear.z = 0.0;
      zero->twist.angular.z = 0.0;
      zero->valid_for.sec = 0;
      zero->valid_for.nanosec = 300'000'000;  // 300ms
      pub_velocity_setpoint_->publish(std::move(zero));
      velocity_ctrl_.reset();
    }
  }
}

}  // namespace drone::control
