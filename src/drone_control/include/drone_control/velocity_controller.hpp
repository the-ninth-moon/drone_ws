#ifndef DRONE_CONTROL__VELOCITY_CONTROLLER_HPP_
#define DRONE_CONTROL__VELOCITY_CONTROLLER_HPP_

#include <cstdint>
#include <string>

namespace drone::control
{

/// Result of a velocity command update
struct VelocityResult
{
  bool accepted = false;
  std::string reason;
};

/// Current velocity setpoint (ENU frame)
struct VelocitySetpoint
{
  float vx = 0.0f;
  float vy = 0.0f;
  float vz = 0.0f;
  float yaw_rate = 0.0f;
  std::string frame;  // "odom" or "base_link"
  bool valid = false;
};

/**
 * @brief Validates and limits velocity commands (ROS-independent, testable).
 *
 * Checks TTL, finite values and frame validity, then applies per-axis speed
 * limits. Publisher freshness is enforced by the watchdog in ControlNode.
 */
class VelocityController
{
public:
  VelocityController();

  /// @brief Process an incoming velocity command.
  /// @param vx,vy,vz Linear velocity in m/s (ENU or FLU depending on frame).
  /// @param yaw_rate Yaw rate in rad/s.
  /// @param frame "odom" or "base_link".
  /// @param valid_for_ns Duration the command is valid for (nanoseconds).
  /// @param received_at_ns Monotonic receipt time used for TTL and watchdog checks.
  ///
  /// The watchdog deliberately uses a local monotonic clock, not ROS time in
  /// the message header. Simulation may run without a /clock publisher, in
  /// which case ROS time remains at zero and can never expire a command.
  VelocityResult update(
    float vx, float vy, float vz, float yaw_rate,
    const std::string & frame,
    int64_t valid_for_ns, int64_t received_at_ns);

  /// Get the current valid setpoint.
  VelocitySetpoint get_setpoint() const { return setpoint_; }

  /// Whether the current setpoint is still fresh (within TTL + grace period).
  bool is_fresh(int64_t now_ns) const;

  /// Reset the controller state (on disconnect or watchdog timeout).
  void reset();

  // Configurable limits
  float max_horizontal_mps{2.0f};
  float max_up_mps{1.0f};
  float max_down_mps{0.7f};
  float max_yaw_rate_rps{0.8f};
  int64_t max_valid_for_ns{500'000'000LL};  // 500 ms
  int64_t command_timeout_ns{300'000'000LL}; // 300 ms grace after TTL

private:
  VelocitySetpoint setpoint_;
  int64_t received_at_ns_{0};
  int64_t valid_for_ns_{0};
  bool has_setpoint_{false};

  static bool is_finite_4(float a, float b, float c, float d);
  static float clamp(float val, float limit);
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__VELOCITY_CONTROLLER_HPP_
