#include "drone_control/velocity_controller.hpp"

#include <algorithm>
#include <cmath>

namespace drone::control
{

VelocityController::VelocityController() = default;

bool VelocityController::is_finite_4(float a, float b, float c, float d)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c) && std::isfinite(d);
}

float VelocityController::clamp(float val, float limit)
{
  return std::max(-limit, std::min(val, limit));
}

VelocityResult VelocityController::update(
  float vx, float vy, float vz, float yaw_rate,
  const std::string & frame,
  int64_t valid_for_ns, int64_t received_at_ns)
{
  VelocityResult result;

  // 1. Frame validation
  if (frame != "odom" && frame != "base_link") {
    result.reason = "Invalid frame: " + frame + " (must be 'odom' or 'base_link')";
    return result;
  }

  // 2. Finite check
  if (!is_finite_4(vx, vy, vz, yaw_rate)) {
    result.reason = "Non-finite velocity values";
    return result;
  }

  // 3. TTL check
  if (valid_for_ns <= 0) {
    result.reason = "valid_for must be positive";
    return result;
  }
  if (valid_for_ns > max_valid_for_ns) {
    result.reason = "valid_for exceeds max (" +
                    std::to_string(valid_for_ns / 1000000) + "ms > " +
                    std::to_string(max_valid_for_ns / 1000000) + "ms)";
    return result;
  }
  // 4. Speed limits (per axis)
  float clamped_vx = clamp(vx, max_horizontal_mps);
  float clamped_vy = clamp(vy, max_horizontal_mps);
  float clamped_vz = vz > 0.0f ? clamp(vz, max_up_mps) : clamp(vz, max_down_mps);
  float clamped_yaw = clamp(yaw_rate, max_yaw_rate_rps);

  // Apply and store
  setpoint_.vx = clamped_vx;
  setpoint_.vy = clamped_vy;
  setpoint_.vz = clamped_vz;
  setpoint_.yaw_rate = clamped_yaw;
  setpoint_.frame = frame;
  setpoint_.valid = true;
  received_at_ns_ = received_at_ns;
  valid_for_ns_ = valid_for_ns;
  has_setpoint_ = true;
  result.accepted = true;
  return result;
}

bool VelocityController::is_fresh(int64_t now_ns) const
{
  if (!has_setpoint_) return false;
  // Fresh if within TTL + command_timeout grace
  int64_t deadline = received_at_ns_ + valid_for_ns_ + command_timeout_ns;
  return now_ns <= deadline;
}

void VelocityController::reset()
{
  setpoint_ = VelocitySetpoint{};
  has_setpoint_ = false;
}

}  // namespace drone::control
