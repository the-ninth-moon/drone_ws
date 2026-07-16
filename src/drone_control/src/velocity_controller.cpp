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
  const std::string & lease_id,
  uint32_t sequence,
  float vx, float vy, float vz, float yaw_rate,
  const std::string & frame,
  int64_t stamp_ns, int64_t valid_for_ns, int64_t now_ns)
{
  VelocityResult result;

  // 1. Frame validation
  if (frame != "odom" && frame != "base_link") {
    result.reason = "Invalid frame: " + frame + " (must be 'odom' or 'base_link')";
    return result;
  }

  // 2. Lease change → reset sequence
  if (lease_id != active_lease_id_) {
    active_lease_id_ = lease_id;
    last_sequence_ = 0;
  }

  // 3. Sequence must be monotonically increasing
  if (sequence <= last_sequence_ && has_setpoint_) {
    result.reason = "Sequence " + std::to_string(sequence) +
                    " <= last " + std::to_string(last_sequence_) + " (rejected)";
    return result;
  }

  // 4. Finite check
  if (!is_finite_4(vx, vy, vz, yaw_rate)) {
    result.reason = "Non-finite velocity values";
    return result;
  }

  // 5. TTL check
  if (valid_for_ns > max_valid_for_ns) {
    result.reason = "valid_for exceeds max (" +
                    std::to_string(valid_for_ns / 1000000) + "ms > " +
                    std::to_string(max_valid_for_ns / 1000000) + "ms)";
    return result;
  }
  int64_t expiry_ns = stamp_ns + valid_for_ns;
  if (now_ns > expiry_ns) {
    result.reason = "Command expired (stamp + valid_for < now)";
    return result;
  }

  // 6. Speed limits (per axis)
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
  last_sequence_ = sequence;
  stamp_ns_ = stamp_ns;
  valid_for_ns_ = valid_for_ns;
  has_setpoint_ = true;
  result.accepted = true;
  return result;
}

bool VelocityController::is_fresh(int64_t now_ns) const
{
  if (!has_setpoint_) return false;
  // Fresh if within TTL + command_timeout grace
  int64_t deadline = stamp_ns_ + valid_for_ns_ + command_timeout_ns;
  return now_ns <= deadline;
}

void VelocityController::reset()
{
  setpoint_ = VelocitySetpoint{};
  active_lease_id_.clear();
  last_sequence_ = 0;
  has_setpoint_ = false;
}

}  // namespace drone::control
