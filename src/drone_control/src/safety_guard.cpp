#include "drone_control/safety_guard.hpp"

namespace drone::control
{

bool SafetyGuard::is_px4_healthy(const TelemetrySnapshot & t)
{
  return t.connected;
}

ResultCode SafetyGuard::can_arm(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t) const
{
  // 10.1: Pre-arm checks
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;
  if (t.failsafe)
    return ResultCode::REJECTED_SAFETY_CHECK;
  if (!t.landed)
    return ResultCode::REJECTED_INVALID_STATE;

  auto state = fsm.state();
  if (state != FlightStateMachine::State::STANDBY)
    return ResultCode::REJECTED_INVALID_STATE;

  // Position and GPS validity recommended but not strictly required for arming
  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_disarm(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t,
  bool force) const
{
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;

  auto state = fsm.state();

  // In-flight disarm is prohibited unless force=true and internal safety source
  const bool in_flight = (state == FlightStateMachine::State::TAKING_OFF ||
                          state == FlightStateMachine::State::FLYING ||
                          state == FlightStateMachine::State::LANDING ||
                          state == FlightStateMachine::State::RETURNING);

  if (in_flight && !force)
    return ResultCode::REJECTED_SAFETY_CHECK;

  // Only allow disarm from armed-related states
  if (state != FlightStateMachine::State::ARMED &&
      state != FlightStateMachine::State::ARMING &&
      !in_flight &&
      state != FlightStateMachine::State::FAILSAFE)
    return ResultCode::REJECTED_INVALID_STATE;

  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_change_mode(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t,
  const std::string & target_mode) const
{
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;

  // Mode changes from STANDBY: only HOLD/MANUAL allowed
  auto state = fsm.state();
  if (state == FlightStateMachine::State::STANDBY) {
    if (target_mode == "EXTERNAL_CONTROL")
      return ResultCode::REJECTED_INVALID_STATE;  // need to be armed first
  }

  if (target_mode != "HOLD" && target_mode != "MANUAL" &&
      target_mode != "EXTERNAL_CONTROL" && target_mode != "TAKEOFF" &&
      target_mode != "LAND")
    return ResultCode::INVALID_ARGUMENT;

  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_rtl(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t) const
{
  // RTL is a safety-oriented command — fewer health restrictions
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;

  auto state = fsm.state();
  // RTL only valid when flying or armed
  if (state != FlightStateMachine::State::ARMED &&
      state != FlightStateMachine::State::TAKING_OFF &&
      state != FlightStateMachine::State::FLYING &&
      state != FlightStateMachine::State::LANDING &&
      state != FlightStateMachine::State::RETURNING)
    return ResultCode::REJECTED_INVALID_STATE;

  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_velocity_control(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t,
  bool allow_ground_test) const
{
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;

  auto state = fsm.state();

  // Allow ground SITL testing if permitted
  if (allow_ground_test &&
      (state == FlightStateMachine::State::ARMED ||
       state == FlightStateMachine::State::ENTERING_OFFBOARD))
    return ResultCode::SUCCESS;

  // Normal case: must be in FLYING or TAKING_OFF
  if (state != FlightStateMachine::State::FLYING &&
      state != FlightStateMachine::State::TAKING_OFF &&
      state != FlightStateMachine::State::ENTERING_OFFBOARD)
    return ResultCode::REJECTED_INVALID_STATE;

  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_takeoff(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t,
  float target_altitude, float min_alt, float max_alt) const
{
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;
  if (t.failsafe)
    return ResultCode::REJECTED_SAFETY_CHECK;

  auto state = fsm.state();
  if (state != FlightStateMachine::State::ARMED &&
      state != FlightStateMachine::State::ENTERING_OFFBOARD &&
      state != FlightStateMachine::State::FLYING)
    return ResultCode::REJECTED_INVALID_STATE;

  if (!t.landed && state == FlightStateMachine::State::ARMED)
    return ResultCode::REJECTED_INVALID_STATE;  // already airborne

  if (target_altitude < min_alt || target_altitude > max_alt)
    return ResultCode::INVALID_ARGUMENT;

  if (!t.position_valid)
    return ResultCode::REJECTED_SAFETY_CHECK;

  return ResultCode::SUCCESS;
}

ResultCode SafetyGuard::can_land(
  const FlightStateMachine & fsm,
  const TelemetrySnapshot & t) const
{
  if (!is_px4_healthy(t))
    return ResultCode::FCU_DISCONNECTED;

  auto state = fsm.state();
  // Must be flying or taking off
  if (state != FlightStateMachine::State::FLYING &&
      state != FlightStateMachine::State::TAKING_OFF &&
      state != FlightStateMachine::State::ARMED)
    return ResultCode::REJECTED_INVALID_STATE;

  return ResultCode::SUCCESS;
}

}  // namespace drone::control
