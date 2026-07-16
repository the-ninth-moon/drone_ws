#ifndef DRONE_CONTROL__FLIGHT_STATE_MACHINE_HPP_
#define DRONE_CONTROL__FLIGHT_STATE_MACHINE_HPP_

#include <cstdint>
#include <string>

namespace drone::control
{

/**
 * @brief Business flight state machine (ROS-independent).
 *
 * States follow PX4 telemetry as the source of truth.
 * Sending a command does NOT equal a state change — we wait for PX4 confirmation.
 */
class FlightStateMachine
{
public:
  enum class State : uint8_t
  {
    DISCONNECTED = 0,
    STANDBY,
    ARMING,
    ARMED,
    ENTERING_OFFBOARD,
    TAKING_OFF,
    FLYING,
    LANDING,
    RETURNING,
    FAILSAFE,
  };

  enum class Event : uint8_t
  {
    PX4_CONNECTED,
    PX4_DISCONNECTED,
    ARM_SENT,
    ARMED_CONFIRMED,
    DISARM_CONFIRMED,
    OFFBOARD_ENTERING,
    OFFBOARD_ACTIVE,
    TAKEOFF_SENT,
    TAKEOFF_CONFIRMED,
    LAND_SENT,
    LAND_CONFIRMED,
    RTL_SENT,
    RTL_CONFIRMED,
    FAILSAFE_DETECTED,
    FAILSAFE_CLEARED,
  };

  enum class Result : uint8_t
  {
    ACCEPTED,
    IGNORED,
    REJECTED,
    INVALID_TRANSITION,
  };

  FlightStateMachine();

  /// Process an event against the current state.
  Result process(Event event);

  State state() const { return state_; }
  const char * state_name() const;

  static const char * state_name(State s);
  static const char * event_name(Event e);

private:
  State state_{State::DISCONNECTED};
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__FLIGHT_STATE_MACHINE_HPP_
