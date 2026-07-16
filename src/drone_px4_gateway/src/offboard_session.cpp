#include "drone_px4_gateway/offboard_session.hpp"
#include "drone_px4_gateway/vehicle_command_sender.hpp"
#include <px4_msgs/msg/vehicle_status.hpp>

namespace drone::px4_gateway
{

OffboardSession::OffboardSession(rclcpp::Node & node, VehicleCommandSender & cmd_sender)
  : node_(node)
  , cmd_sender_(cmd_sender)
{
  pub_mode_ = node_.create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode", rclcpp::QoS(1).best_effort().transient_local());
  pub_setpoint_ = node_.create_publisher<px4_msgs::msg::TrajectorySetpoint>(
    "/fmu/in/trajectory_setpoint", rclcpp::QoS(1).best_effort().transient_local());

  auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
  timer_ = node_.create_wall_timer(period, [this]() { publish_setpoint(); });
  // Timer starts but only publishes when state != IDLE
}

const char * OffboardSession::state_name() const
{
  switch (state_) {
    case State::IDLE:        return "IDLE";
    case State::PRESENDING:  return "PRESENDING";
    case State::ACTIVE:      return "ACTIVE";
    case State::BRAKING:     return "BRAKING";
    default: return "UNKNOWN";
  }
}

bool OffboardSession::presend_ready()
{
  if (state_ != State::PRESENDING) return false;
  auto elapsed = (steady_clock_.now() - presend_start_).seconds();
  return elapsed >= presend_duration_s_;
}

void OffboardSession::start_presend()
{
  RCLCPP_INFO(node_.get_logger(), "Offboard: starting pre-send");
  state_ = State::PRESENDING;
  mode_request_sent_ = false;
  presend_start_ = steady_clock_.now();
  vx_ = vy_ = vz_ = yaw_rate_ = 0.0f;
}

void OffboardSession::enter_offboard()
{
  if (!presend_ready()) {
    RCLCPP_WARN(node_.get_logger(), "Offboard: pre-send not ready, refusing to enter");
    return;
  }
  RCLCPP_INFO(node_.get_logger(), "Offboard: requesting PX4 OFFBOARD mode");
  send_mode_command("OFFBOARD");
  mode_request_sent_ = true;
}

void OffboardSession::on_offboard_status(bool offboard)
{
  if (offboard && state_ == State::PRESENDING && mode_request_sent_) {
    state_ = State::ACTIVE;
    RCLCPP_INFO(node_.get_logger(), "Offboard: PX4 confirmed ACTIVE");
  } else if (!offboard && state_ == State::ACTIVE) {
    RCLCPP_WARN(node_.get_logger(), "Offboard: PX4 left OFFBOARD, clearing session");
    state_ = State::IDLE;
    mode_request_sent_ = false;
    vx_ = vy_ = vz_ = yaw_rate_ = 0.0f;
  }
}

void OffboardSession::update_px4_timestamp(uint64_t timestamp_us)
{
  px4_timestamp_us_.store(timestamp_us, std::memory_order_relaxed);
}

void OffboardSession::update_setpoint(float vx, float vy, float vz, float yaw_rate)
{
  vx_ = vx;
  vy_ = vy;
  vz_ = vz;
  yaw_rate_ = yaw_rate;
}

void OffboardSession::exit_offboard()
{
  RCLCPP_INFO(node_.get_logger(), "Offboard: exiting, braking");
  state_ = State::BRAKING;
  brake_start_ = steady_clock_.now();
  vx_ = vy_ = vz_ = yaw_rate_ = 0.0f;
}

void OffboardSession::publish_setpoint()
{
  if (state_ == State::IDLE) return;

  if (state_ == State::PRESENDING && presend_ready() && !mode_request_sent_) {
    enter_offboard();
  }

  // Check brake timeout
  if (state_ == State::BRAKING) {
    auto elapsed = (steady_clock_.now() - brake_start_).seconds();
    if (elapsed >= brake_duration_s_) {
      // Done braking — switch to HOLD and go idle
      send_mode_command("HOLD");
      state_ = State::IDLE;
      RCLCPP_INFO(node_.get_logger(), "Offboard: brake complete, returned to HOLD");
      return;
    }
  }

  // Publish OffboardControlMode (velocity control)
  px4_msgs::msg::OffboardControlMode mode_msg;
  mode_msg.timestamp = px4_timestamp_us_.fetch_add(1, std::memory_order_relaxed);
  mode_msg.velocity = true;
  mode_msg.position = false;
  mode_msg.acceleration = false;
  mode_msg.attitude = false;
  mode_msg.body_rate = false;
  mode_msg.actuator = false;
  pub_mode_->publish(mode_msg);

  // Publish TrajectorySetpoint
  px4_msgs::msg::TrajectorySetpoint sp;
  sp.timestamp = px4_timestamp_us_.fetch_add(1, std::memory_order_relaxed);
  // Convert ENU velocity to NED for PX4
  float nx, ny, nz;
  const float vx = state_ == State::ACTIVE ? vx_ : 0.0f;
  const float vy = state_ == State::ACTIVE ? vy_ : 0.0f;
  const float vz = state_ == State::ACTIVE ? vz_ : 0.0f;
  const float yaw_rate = state_ == State::ACTIVE ? yaw_rate_ : 0.0f;
  enu_to_ned_velocity(vx, vy, vz, nx, ny, nz);
  sp.velocity[0] = nx;
  sp.velocity[1] = ny;
  sp.velocity[2] = nz;
  // Position: NaN = "don't control this"
  sp.position[0] = std::numeric_limits<float>::quiet_NaN();
  sp.position[1] = std::numeric_limits<float>::quiet_NaN();
  sp.position[2] = std::numeric_limits<float>::quiet_NaN();
  // Yaw
  sp.yaw = std::numeric_limits<float>::quiet_NaN();  // don't control yaw angle
  sp.yawspeed = yaw_rate;  // control yaw rate
  // Acceleration: NaN = don't control
  sp.acceleration[0] = std::numeric_limits<float>::quiet_NaN();
  sp.acceleration[1] = std::numeric_limits<float>::quiet_NaN();
  sp.acceleration[2] = std::numeric_limits<float>::quiet_NaN();

  pub_setpoint_->publish(sp);
}

void OffboardSession::send_mode_command(const std::string & mode)
{
  // Map semantic mode to PX4 nav_state
  uint8_t main_mode;
  uint8_t sub_mode = 0;
  if (mode == "OFFBOARD") {
    main_mode = 6;
  } else if (mode == "HOLD") {
    main_mode = 4;
    sub_mode = 3;
  } else if (mode == "MANUAL") {
    main_mode = 1;
  } else {
    RCLCPP_ERROR(node_.get_logger(), "Offboard: unknown mode %s", mode.c_str());
    return;
  }
  cmd_sender_.send_set_mode(main_mode, sub_mode);
}

void OffboardSession::enu_to_ned_velocity(
  float ex, float ey, float ez, float & nx, float & ny, float & nz)
{
  // ENU→NED: (east, north, up) → (north, east, down) = (ey, ex, -ez)
  nx = ey;
  ny = ex;
  nz = -ez;
}

}  // namespace drone::px4_gateway
