#ifndef DRONE_CONTROL__COMMAND_ARBITER_HPP_
#define DRONE_CONTROL__COMMAND_ARBITER_HPP_

#include "drone_control/control_lease.hpp"

#include <mutex>
#include <string>

namespace drone::control
{

struct AcquireResult
{
  bool granted = false;
  std::string lease_id;
  ControlLease::TimePoint expires_at;
  std::string reason;
};

struct ReleaseResult
{
  bool released = false;
  std::string reason;
};

/**
 * @brief Manages control lease acquisition, release, and preemption (ROS-independent).
 *
 * Thread-safe. Rules:
 * - Only ONE active motion control lease at a time.
 * - Higher priority can preempt lower priority (logged).
 * - Same priority does NOT preempt unexpired lease.
 * - safety priority (255) is internal only, never exposed externally.
 */
class CommandArbiter
{
public:
  CommandArbiter();

  using Clock = ControlLease::Clock;
  using TimePoint = ControlLease::TimePoint;

  /// Attempt to acquire a control lease.
  AcquireResult acquire(const std::string & requester, uint8_t priority,
                        std::chrono::milliseconds duration);

  /// Release a lease by ID.
  ReleaseResult release(const std::string & lease_id);

  /// Get the currently active lease (copy).
  ControlLease get_active_lease() const;

  /// Check if a given lease_id is the current active (non-expired) lease.
  bool is_current_lease(const std::string & lease_id) const;

  /// Revoke the active lease (safety event, disconnect, etc.).
  void revoke_active(const std::string & reason);

  /// Check and expire the active lease if past its expiration time.
  void check_expiry();

private:
  std::string generate_lease_id() const;

  mutable std::mutex mutex_;
  ControlLease active_lease_;
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__COMMAND_ARBITER_HPP_
