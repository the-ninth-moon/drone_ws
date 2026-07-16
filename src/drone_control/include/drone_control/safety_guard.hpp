#ifndef DRONE_CONTROL__SAFETY_GUARD_HPP_
#define DRONE_CONTROL__SAFETY_GUARD_HPP_

#include "drone_control/flight_state_machine.hpp"
#include "drone_control/unified_result.hpp"
#include <string>

namespace drone::control
{

// Forward declarations for telemetry snapshot
struct TelemetrySnapshot
{
  bool connected = false;
  bool armed = false;
  bool landed = true;
  bool offboard = false;
  bool failsafe = false;
  bool position_valid = false;
  bool gps_valid = false;
  float battery_pct = 1.0f;
  std::string flight_mode;
};

/**
 * @brief Safety guard that validates commands before execution (ROS-independent).
 */
class SafetyGuard
{
public:
  SafetyGuard() = default;

  /// Check if arming is allowed given the current state and telemetry.
  ResultCode can_arm(const FlightStateMachine & fsm,
                     const TelemetrySnapshot & telemetry) const;

  /// Check if disarming is allowed.
  /// @param force If true, bypass the "not in flight" restriction (safety only).
  ResultCode can_disarm(const FlightStateMachine & fsm,
                        const TelemetrySnapshot & telemetry,
                        bool force) const;

  /// Check if a mode change is allowed.
  ResultCode can_change_mode(const FlightStateMachine & fsm,
                             const TelemetrySnapshot & telemetry,
                             const std::string & target_mode) const;

  /// Check if RTL is allowed (safety-critical, relaxed health requirements).
  ResultCode can_rtl(const FlightStateMachine & fsm,
                     const TelemetrySnapshot & telemetry) const;

  /// Check if velocity control is allowed (Phase 5).
  ResultCode can_velocity_control(const FlightStateMachine & fsm,
                                  const TelemetrySnapshot & telemetry,
                                  bool allow_ground_test) const;

  /// Check takeoff preconditions (Phase 6).
  ResultCode can_takeoff(const FlightStateMachine & fsm,
                         const TelemetrySnapshot & telemetry,
                         float target_altitude, float min_alt, float max_alt) const;

  /// Check land preconditions (Phase 6).
  ResultCode can_land(const FlightStateMachine & fsm,
                      const TelemetrySnapshot & telemetry) const;

private:
  /// PX4 connection is required for all commands.
  static bool is_px4_healthy(const TelemetrySnapshot & t);
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__SAFETY_GUARD_HPP_
