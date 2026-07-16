#include <gtest/gtest.h>
#include <cmath>
#include "drone_control/velocity_controller.hpp"

using namespace drone::control;

TEST(VelocityController, ValidCommandAccepted)
{
  VelocityController vc;
  auto r = vc.update(1.0f, 0.0f, 0.0f, 0.0f,
                     "odom", 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
  EXPECT_TRUE(vc.is_fresh(1000000000LL));
  EXPECT_EQ(vc.get_setpoint().vx, 1.0f);
}

TEST(VelocityController, RejectsInvalidFrame)
{
  VelocityController vc;
  auto r = vc.update(1.0f, 0.0f, 0.0f, 0.0f,
                     "invalid_frame", 200000000LL, 1000000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, RejectsNonPositiveTtl)
{
  VelocityController vc;
  auto r = vc.update(1.0f, 0.0f, 0.0f, 0.0f,
                     "odom", 0LL, 1000000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, RejectsNonFinite)
{
  VelocityController vc;
  auto r = vc.update(NAN, 0.0f, 0.0f, 0.0f,
                     "odom", 200000000LL, 1000000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, ClampsHorizontalSpeed)
{
  VelocityController vc;
  vc.max_horizontal_mps = 2.0f;
  auto r = vc.update(5.0f, 3.0f, 0.0f, 0.0f,
                     "odom", 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
  EXPECT_EQ(vc.get_setpoint().vx, 2.0f);  // clamped to limit
  EXPECT_EQ(vc.get_setpoint().vy, 2.0f);  // clamped to limit
}

TEST(VelocityController, ClampsVerticalAsymmetric)
{
  VelocityController vc;
  vc.max_up_mps = 1.0f;
  vc.max_down_mps = 0.7f;
  auto r_up = vc.update(0.0f, 0.0f, 5.0f, 0.0f,
                        "odom", 200000000LL, 1000000000LL);
  EXPECT_EQ(vc.get_setpoint().vz, 1.0f);  // clamped up

  auto r_down = vc.update(0.0f, 0.0f, -5.0f, 0.0f,
                          "odom", 200000000LL, 2000000000LL);
  EXPECT_EQ(vc.get_setpoint().vz, -0.7f);  // clamped down
}

TEST(VelocityController, IsFreshReturnsFalseWhenExpired)
{
  VelocityController vc;
  vc.update(1.0f, 0.0f, 0.0f, 0.0f,
            "odom", 200000000LL, 1000000000LL);
  EXPECT_TRUE(vc.is_fresh(1000000000LL));
  EXPECT_TRUE(vc.is_fresh(1500000000LL));  // within command_timeout grace
  EXPECT_FALSE(vc.is_fresh(2000000000LL)); // past grace period
}

TEST(VelocityController, BaseLinkFrameAccepted)
{
  VelocityController vc;
  auto r = vc.update(0.0f, 1.0f, 0.0f, 0.1f,
                     "base_link", 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
}

TEST(VelocityController, ResetClearsState)
{
  VelocityController vc;
  vc.update(1.0f, 0.0f, 0.0f, 0.0f,
            "odom", 200000000LL, 1000000000LL);
  EXPECT_TRUE(vc.get_setpoint().valid);
  vc.reset();
  EXPECT_FALSE(vc.get_setpoint().valid);
  EXPECT_FALSE(vc.is_fresh(1000000000LL));
}
