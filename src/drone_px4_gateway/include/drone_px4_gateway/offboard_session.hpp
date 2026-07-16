#ifndef DRONE_PX4_GATEWAY__OFFBOARD_SESSION_HPP_
#define DRONE_PX4_GATEWAY__OFFBOARD_SESSION_HPP_

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

#include <cstdint>
#include <atomic>
#include <string>

namespace drone::px4_gateway
{

// Forward declaration
class VehicleCommandSender;

/**
 * @brief Manages the PX4 Offboard control lifecycle: pre-send, keepalive, exit.
 *
 * State machine: IDLE → PRESENDING → ACTIVE → BRAKING → IDLE
 *
 * PRESENDING: sends zero-velocity setpoints at 20Hz for a minimum duration
 *             before requesting mode switch to OFFBOARD.
 * ACTIVE:     maintains 20Hz setpoint stream with the current velocity command.
 *             PX4 requires setpoints at >2Hz; if they stop, PX4 triggers failsafe.
 * BRAKING:    sends zero-velocity for a short window before exiting.
 */
class OffboardSession
{
public:
  enum class State : uint8_t
  {
    IDLE,
    PRESENDING,
    ACTIVE,
    BRAKING,
  };

  OffboardSession(rclcpp::Node & node, VehicleCommandSender & cmd_sender);

  /// Start pre-sending zero setpoints (transitions IDLE→PRESENDING).
  void start_presend();

  /// Request mode switch to OFFBOARD after pre-send is satisfied.
  /// Returns to IDLE if mode switch was sent. Caller should monitor telemetry for confirmation.
  void enter_offboard();

  /// Update the session from PX4 VehicleStatus telemetry.
  void on_offboard_status(bool offboard);

  /// Update PX4 boot-time timestamp used by fmu/in setpoint messages.
  void update_px4_timestamp(uint64_t timestamp_us);

  /// Update the current velocity setpoint (ENU frame, m/s and rad/s).
  /// Only effective in ACTIVE state.
  void update_setpoint(float vx, float vy, float vz, float yaw_rate);

  /// Begin exit: brake with zero velocity, then leave offboard.
  void exit_offboard();

  State state() const { return state_; }
  const char * state_name() const;

  /// Whether we've been pre-sending long enough to request mode switch.
  bool presend_ready();

private:
  void publish_setpoint();
  void send_mode_command(const std::string & mode);

  rclcpp::Node & node_;
  VehicleCommandSender & cmd_sender_;

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_setpoint_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_{State::IDLE};
  bool mode_request_sent_{false};
  std::atomic<uint64_t> px4_timestamp_us_{0};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  // Current setpoint (in ENU frame — will be converted to NED for PX4)
  float vx_{0.0f}, vy_{0.0f}, vz_{0.0f}, yaw_rate_{0.0f};

  // Pre-send timing
  rclcpp::Time presend_start_{0, 0, RCL_STEADY_TIME};
  double presend_duration_s_{2.0};  // minimum 2 seconds of pre-send

  // Braking timing
  rclcpp::Time brake_start_{0, 0, RCL_STEADY_TIME};
  double brake_duration_s_{2.0};

  // Publish rate
  double publish_rate_hz_{20.0};

  // Convert ENU velocity to NED for PX4 TrajectorySetpoint
  static void enu_to_ned_velocity(float ex, float ey, float ez,
                                  float & nx, float & ny, float & nz);
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__OFFBOARD_SESSION_HPP_
