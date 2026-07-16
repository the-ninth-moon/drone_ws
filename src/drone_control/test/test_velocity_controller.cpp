#include <gtest/gtest.h>
#include <cmath>
#include "drone_control/velocity_controller.hpp"

using namespace drone::control;

TEST(VelocityController, ValidCommandAccepted)
{
  VelocityController vc;
  auto r = vc.update("lease-1", 1, 1.0f, 0.0f, 0.0f, 0.0f,
                     "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
  EXPECT_TRUE(vc.is_fresh(1000000000LL));
  EXPECT_EQ(vc.get_setpoint().vx, 1.0f);
}

TEST(VelocityController, RejectsInvalidFrame)
{
  VelocityController vc;
  auto r = vc.update("lease-1", 1, 1.0f, 0.0f, 0.0f, 0.0f,
                     "invalid_frame", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, RejectsNonMonotonicSequence)
{
  VelocityController vc;
  auto r1 = vc.update("lease-1", 5, 1.0f, 0.0f, 0.0f, 0.0f,
                      "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(r1.accepted);
  auto r2 = vc.update("lease-1", 3, 2.0f, 0.0f, 0.0f, 0.0f,
                      "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_FALSE(r2.accepted);
}

TEST(VelocityController, NewLeaseResetsSequence)
{
  VelocityController vc;
  vc.update("lease-1", 10, 1.0f, 0.0f, 0.0f, 0.0f,
            "odom", 1000000000LL, 200000000LL, 1000000000LL);
  auto r = vc.update("lease-2", 1, 1.0f, 0.0f, 0.0f, 0.0f,
                     "odom", 2000000000LL, 200000000LL, 2000000000LL);
  EXPECT_TRUE(r.accepted) << "New lease should reset sequence tracking";
}

TEST(VelocityController, RejectsExpiredCommand)
{
  VelocityController vc;
  // stamp=1000ms, valid_for=200ms, now=1500ms → expired
  auto r = vc.update("lease-1", 1, 1.0f, 0.0f, 0.0f, 0.0f,
                     "odom", 1000000000LL, 200000000LL, 1500000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, RejectsNonFinite)
{
  VelocityController vc;
  auto r = vc.update("lease-1", 1, NAN, 0.0f, 0.0f, 0.0f,
                     "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_FALSE(r.accepted);
}

TEST(VelocityController, ClampsHorizontalSpeed)
{
  VelocityController vc;
  vc.max_horizontal_mps = 2.0f;
  auto r = vc.update("lease-1", 1, 5.0f, 3.0f, 0.0f, 0.0f,
                     "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
  EXPECT_EQ(vc.get_setpoint().vx, 2.0f);  // clamped to limit
  EXPECT_EQ(vc.get_setpoint().vy, 2.0f);  // clamped to limit
}

TEST(VelocityController, ClampsVerticalAsymmetric)
{
  VelocityController vc;
  vc.max_up_mps = 1.0f;
  vc.max_down_mps = 0.7f;
  auto r_up = vc.update("lease-1", 1, 0.0f, 0.0f, 5.0f, 0.0f,
                        "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_EQ(vc.get_setpoint().vz, 1.0f);  // clamped up

  auto r_down = vc.update("lease-1", 2, 0.0f, 0.0f, -5.0f, 0.0f,
                          "odom", 2000000000LL, 200000000LL, 2000000000LL);
  EXPECT_EQ(vc.get_setpoint().vz, -0.7f);  // clamped down
}

TEST(VelocityController, IsFreshReturnsFalseWhenExpired)
{
  VelocityController vc;
  vc.update("lease-1", 1, 1.0f, 0.0f, 0.0f, 0.0f,
            "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(vc.is_fresh(1000000000LL));
  EXPECT_TRUE(vc.is_fresh(1500000000LL));  // within command_timeout grace
  EXPECT_FALSE(vc.is_fresh(2000000000LL)); // past grace period
}

TEST(VelocityController, BaseLinkFrameAccepted)
{
  VelocityController vc;
  auto r = vc.update("lease-1", 1, 0.0f, 1.0f, 0.0f, 0.1f,
                     "base_link", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(r.accepted);
}

TEST(VelocityController, ResetClearsState)
{
  VelocityController vc;
  vc.update("lease-1", 1, 1.0f, 0.0f, 0.0f, 0.0f,
            "odom", 1000000000LL, 200000000LL, 1000000000LL);
  EXPECT_TRUE(vc.get_setpoint().valid);
  vc.reset();
  EXPECT_FALSE(vc.get_setpoint().valid);
  EXPECT_FALSE(vc.is_fresh(1000000000LL));
}
