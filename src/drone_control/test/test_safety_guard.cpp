#include <gtest/gtest.h>
#include "drone_control/safety_guard.hpp"

using namespace drone::control;

static TelemetrySnapshot healthy_on_ground()
{
  TelemetrySnapshot t;
  t.connected = true;
  t.armed = false;
  t.landed = true;
  t.position_valid = true;
  t.gps_valid = true;
  t.battery_pct = 0.8f;
  return t;
}

TEST(SafetyGuard, ArmAllowedWhenHealthy)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  auto t = healthy_on_ground();
  EXPECT_EQ(SafetyGuard().can_arm(fsm, t), ResultCode::SUCCESS);
}

TEST(SafetyGuard, ArmRejectedWhenDisconnected)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  auto t = healthy_on_ground();
  t.connected = false;
  EXPECT_EQ(SafetyGuard().can_arm(fsm, t), ResultCode::FCU_DISCONNECTED);
}

TEST(SafetyGuard, ArmRejectedWhenFailsafe)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  auto t = healthy_on_ground();
  t.failsafe = true;
  EXPECT_EQ(SafetyGuard().can_arm(fsm, t), ResultCode::REJECTED_SAFETY_CHECK);
}

TEST(SafetyGuard, DisarmInFlightRejectedWithoutForce)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  fsm.process(FlightStateMachine::Event::ARM_SENT);
  fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED);
  fsm.process(FlightStateMachine::Event::TAKEOFF_SENT);
  auto t = healthy_on_ground();
  t.landed = false;
  EXPECT_EQ(SafetyGuard().can_disarm(fsm, t, false), ResultCode::REJECTED_SAFETY_CHECK);
}

TEST(SafetyGuard, DisarmInFlightAllowedWithForce)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  fsm.process(FlightStateMachine::Event::ARM_SENT);
  fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED);
  fsm.process(FlightStateMachine::Event::TAKEOFF_SENT);
  auto t = healthy_on_ground();
  t.landed = false;
  EXPECT_EQ(SafetyGuard().can_disarm(fsm, t, true), ResultCode::SUCCESS);
}

TEST(SafetyGuard, RtlOnlyWhenArmedOrFlying)
{
  FlightStateMachine fsm;
  fsm.process(FlightStateMachine::Event::PX4_CONNECTED);
  auto t = healthy_on_ground();
  EXPECT_EQ(SafetyGuard().can_rtl(fsm, t), ResultCode::REJECTED_INVALID_STATE);

  fsm.process(FlightStateMachine::Event::ARM_SENT);
  fsm.process(FlightStateMachine::Event::ARMED_CONFIRMED);
  EXPECT_EQ(SafetyGuard().can_rtl(fsm, t), ResultCode::SUCCESS);
}
