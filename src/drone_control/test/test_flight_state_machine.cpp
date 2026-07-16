#include <gtest/gtest.h>
#include "drone_control/flight_state_machine.hpp"

using namespace drone::control;
using R = FlightStateMachine::Result;

TEST(Fsm, InitialStateIsDisconnected)
{
  FlightStateMachine fsm;
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::DISCONNECTED);
}

TEST(Fsm, ConnectTransitionsToStandby)
{
  FlightStateMachine fsm;
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::PX4_CONNECTED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::STANDBY);
}

TEST(Fsm, DisconnectFromStandby)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::PX4_DISCONNECTED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::DISCONNECTED);
}

TEST(Fsm, ArmSequence)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::ARM_SENT), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::ARMING);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::ARMED);
}

TEST(Fsm, DisarmFromArmed)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  fsm.process(FlightStateMachine::Event::ARM_SENT);
  fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::DISARM_CONFIRMED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::STANDBY);
}

TEST(Fsm, RtlFromArmed)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  fsm.process(FlightStateMachine::Event::ARM_SENT);
  fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::RTL_SENT), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::RETURNING);
}

TEST(Fsm, FailsafeFromAnyState)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::FAILSAFE_DETECTED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::FAILSAFE);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::FAILSAFE_CLEARED), R::ACCEPTED);
  EXPECT_EQ(fsm.state(), FlightStateMachine::State::STANDBY);
}

TEST(Fsm, ArmWithoutConnection)
{
  FlightStateMachine fsm;
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::ARM_SENT), R::INVALID_TRANSITION);
}

TEST(Fsm, DuplicateConnectIgnored)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  EXPECT_EQ(fsm.process(FlightStateMachine::Event::PX4_CONNECTED), R::INVALID_TRANSITION);
}
