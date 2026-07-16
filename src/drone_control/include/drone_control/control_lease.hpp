#ifndef DRONE_CONTROL__CONTROL_LEASE_HPP_
#define DRONE_CONTROL__CONTROL_LEASE_HPP_

#include <chrono>
#include <cstdint>
#include <string>

namespace drone::control
{

/// Priority constants
constexpr uint8_t PRIORITY_YOPO    = 50;
constexpr uint8_t PRIORITY_REMOTE  = 60;
constexpr uint8_t PRIORITY_CLI     = 100;
constexpr uint8_t PRIORITY_SAFETY  = 255;  // internal only

/**
 * @brief Value object representing a control lease for motion authority.
 */
class ControlLease
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  ControlLease() = default;

  ControlLease(std::string lease_id, std::string requester, uint8_t priority,
               TimePoint expires_at)
    : lease_id_(std::move(lease_id)),
      requester_(std::move(requester)),
      priority_(priority),
      expires_at_(expires_at)
  {
  }

  const std::string & lease_id() const { return lease_id_; }
  const std::string & requester() const { return requester_; }
  uint8_t priority() const { return priority_; }
  TimePoint expires_at() const { return expires_at_; }

  /// Check if the lease has expired (current time >= expiration).
  bool is_expired(TimePoint now) const { return now >= expires_at_; }

  /// Check if this lease can be preempted by another priority.
  bool can_be_preempted_by(uint8_t other_priority) const
  {
    return other_priority > priority_;
  }

  /// Whether this lease is active (non-empty lease_id).
  bool is_active() const { return !lease_id_.empty(); }

private:
  std::string lease_id_;
  std::string requester_;
  uint8_t priority_{0};
  TimePoint expires_at_{};
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__CONTROL_LEASE_HPP_
