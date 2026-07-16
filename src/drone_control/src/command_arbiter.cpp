#include "drone_control/command_arbiter.hpp"

#include <uuid/uuid.h>

namespace drone::control
{

CommandArbiter::CommandArbiter() = default;

std::string CommandArbiter::generate_lease_id() const
{
  uuid_t uuid;
  uuid_generate_random(uuid);
  char buf[37];
  uuid_unparse_lower(uuid, buf);
  return {buf};
}

AcquireResult CommandArbiter::acquire(
  const std::string & requester, uint8_t priority,
  std::chrono::milliseconds duration)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto now = Clock::now();

  AcquireResult result;

  // Safety priority always acquires (preempt everything)
  if (priority >= PRIORITY_SAFETY) {
    active_lease_ = ControlLease(generate_lease_id(), requester, priority, now + duration);
    result.granted = true;
    result.lease_id = active_lease_.lease_id();
    result.expires_at = active_lease_.expires_at();
    result.reason = "Preempted by safety source";
    return result;
  }

  // Check for active unexpired lease
  if (active_lease_.is_active() && !active_lease_.is_expired(now)) {
    if (!active_lease_.can_be_preempted_by(priority)) {
      result.granted = false;
      result.reason = "Lease held by '" + active_lease_.requester() +
                      "' (priority=" + std::to_string(active_lease_.priority()) + ")";
      return result;
    }
    result.reason = "Preempted '" + active_lease_.requester() + "'";
  }

  active_lease_ = ControlLease(generate_lease_id(), requester, priority, now + duration);
  result.granted = true;
  result.lease_id = active_lease_.lease_id();
  result.expires_at = active_lease_.expires_at();
  return result;
}

ReleaseResult CommandArbiter::release(const std::string & lease_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ReleaseResult result;
  if (!active_lease_.is_active()) {
    result.reason = "No active lease";
    return result;
  }
  if (active_lease_.lease_id() != lease_id) {
    result.reason = "Lease ID mismatch";
    return result;
  }
  active_lease_ = ControlLease{};
  result.released = true;
  return result;
}

ControlLease CommandArbiter::get_active_lease() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_lease_;
}

bool CommandArbiter::is_current_lease(const std::string & lease_id) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_lease_.is_active() &&
         !active_lease_.is_expired(Clock::now()) &&
         active_lease_.lease_id() == lease_id;
}

void CommandArbiter::revoke_active(const std::string & /*reason*/)
{
  std::lock_guard<std::mutex> lock(mutex_);
  active_lease_ = ControlLease{};
}

void CommandArbiter::check_expiry()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (active_lease_.is_active() && active_lease_.is_expired(Clock::now())) {
    active_lease_ = ControlLease{};
  }
}

}  // namespace drone::control
