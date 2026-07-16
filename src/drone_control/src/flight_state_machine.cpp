#include "drone_control/flight_state_machine.hpp"

namespace drone::control
{

using S = FlightStateMachine::State;
using E = FlightStateMachine::Event;
using R = FlightStateMachine::Result;

FlightStateMachine::FlightStateMachine() : state_(S::DISCONNECTED) {}

const char * FlightStateMachine::state_name(State s)
{
  switch (s) {
    case S::DISCONNECTED:       return "DISCONNECTED";
    case S::STANDBY:            return "STANDBY";
    case S::ARMING:             return "ARMING";
    case S::ARMED:              return "ARMED";
    case S::ENTERING_OFFBOARD:  return "ENTERING_OFFBOARD";
    case S::TAKING_OFF:         return "TAKING_OFF";
    case S::FLYING:             return "FLYING";
    case S::LANDING:            return "LANDING";
    case S::RETURNING:          return "RETURNING";
    case S::FAILSAFE:           return "FAILSAFE";
    default: return "UNKNOWN";
  }
}

const char * FlightStateMachine::state_name() const { return state_name(state_); }

const char * FlightStateMachine::event_name(Event e)
{
  switch (e) {
    case E::PX4_CONNECTED:     return "PX4_CONNECTED";
    case E::PX4_DISCONNECTED:  return "PX4_DISCONNECTED";
    case E::ARM_SENT:          return "ARM_SENT";
    case E::ARMED_CONFIRMED:   return "ARMED_CONFIRMED";
    case E::DISARM_CONFIRMED:  return "DISARM_CONFIRMED";
    case E::OFFBOARD_ENTERING: return "OFFBOARD_ENTERING";
    case E::OFFBOARD_ACTIVE:   return "OFFBOARD_ACTIVE";
    case E::TAKEOFF_SENT:      return "TAKEOFF_SENT";
    case E::TAKEOFF_CONFIRMED: return "TAKEOFF_CONFIRMED";
    case E::LAND_SENT:         return "LAND_SENT";
    case E::LAND_CONFIRMED:    return "LAND_CONFIRMED";
    case E::RTL_SENT:          return "RTL_SENT";
    case E::RTL_CONFIRMED:     return "RTL_CONFIRMED";
    case E::FAILSAFE_DETECTED: return "FAILSAFE_DETECTED";
    case E::FAILSAFE_CLEARED:  return "FAILSAFE_CLEARED";
    default: return "UNKNOWN";
  }
}

FlightStateMachine::Result FlightStateMachine::process(Event event)
{
  switch (state_) {
    case S::DISCONNECTED:
      if (event == E::PX4_CONNECTED)  { state_ = S::STANDBY; return R::ACCEPTED; }
      if (event == E::PX4_DISCONNECTED) return R::IGNORED;
      break;

    case S::STANDBY:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::ARM_SENT)         { state_ = S::ARMING;      return R::ACCEPTED; }
      // Telemetry is authoritative. This also recovers when an external source
      // arms PX4 or the brief ARMING state was not observed by this process.
      if (event == E::ARMED_CONFIRMED)  { state_ = S::ARMED;       return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::ARMING:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::ARMED_CONFIRMED)  { state_ = S::ARMED;       return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::ARMED:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::OFFBOARD_ENTERING) { state_ = S::ENTERING_OFFBOARD; return R::ACCEPTED; }
      if (event == E::TAKEOFF_SENT)     { state_ = S::TAKING_OFF;  return R::ACCEPTED; }
      if (event == E::RTL_SENT)         { state_ = S::RETURNING;   return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::ENTERING_OFFBOARD:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::OFFBOARD_ACTIVE)  { state_ = S::FLYING;      return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::TAKING_OFF:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::TAKEOFF_CONFIRMED) { state_ = S::FLYING;     return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::FLYING:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::LAND_SENT)        { state_ = S::LANDING;     return R::ACCEPTED; }
      if (event == E::RTL_SENT)         { state_ = S::RETURNING;   return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::LANDING:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::LAND_CONFIRMED)   { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::RETURNING:
      if (event == E::PX4_DISCONNECTED) { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::DISARM_CONFIRMED) { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::RTL_CONFIRMED)    { state_ = S::STANDBY;     return R::ACCEPTED; }
      if (event == E::FAILSAFE_DETECTED) { state_ = S::FAILSAFE;  return R::ACCEPTED; }
      break;

    case S::FAILSAFE:
      if (event == E::PX4_DISCONNECTED)  { state_ = S::DISCONNECTED; return R::ACCEPTED; }
      if (event == E::FAILSAFE_CLEARED)  { state_ = S::STANDBY;     return R::ACCEPTED; }
      break;
  }

  return R::INVALID_TRANSITION;
}

}  // namespace drone::control
