#include <gtest/gtest.h>
#include <cmath>

#include "drone_px4_gateway/coordinate_converter.hpp"

using drone::px4_gateway::CoordinateConverter;

constexpr double EPS = 1e-9;

// ── NED ↔ ENU position tests ──

TEST(CoordinateConverter, NedPositionToEnu_East)
{
  // In NED: East is (0, 1, 0) → ENU should be (1, 0, 0)
  Eigen::Vector3d ned(0.0, 1.0, 0.0);
  Eigen::Vector3d enu = CoordinateConverter::ned_to_enu_position(ned);
  EXPECT_NEAR(enu.x(), 1.0, EPS);
  EXPECT_NEAR(enu.y(), 0.0, EPS);
  EXPECT_NEAR(enu.z(), 0.0, EPS);
}

TEST(CoordinateConverter, NedPositionToEnu_North)
{
  // In NED: North is (1, 0, 0) → ENU should be (0, 1, 0)
  Eigen::Vector3d ned(1.0, 0.0, 0.0);
  Eigen::Vector3d enu = CoordinateConverter::ned_to_enu_position(ned);
  EXPECT_NEAR(enu.x(), 0.0, EPS);
  EXPECT_NEAR(enu.y(), 1.0, EPS);
  EXPECT_NEAR(enu.z(), 0.0, EPS);
}

TEST(CoordinateConverter, NedPositionToEnu_Up)
{
  // In NED: Up is (0, 0, -1) → ENU should be (0, 0, 1)
  Eigen::Vector3d ned(0.0, 0.0, -1.0);
  Eigen::Vector3d enu = CoordinateConverter::ned_to_enu_position(ned);
  EXPECT_NEAR(enu.x(), 0.0, EPS);
  EXPECT_NEAR(enu.y(), 0.0, EPS);
  EXPECT_NEAR(enu.z(), 1.0, EPS);
}

// ── NED ↔ ENU velocity tests ──

TEST(CoordinateConverter, NedVelocityToEnu)
{
  Eigen::Vector3d ned_vel(2.0, 3.0, -4.0);
  Eigen::Vector3d enu_vel = CoordinateConverter::ned_to_enu_velocity(ned_vel);
  EXPECT_NEAR(enu_vel.x(), 3.0, EPS);   // east = ned_y
  EXPECT_NEAR(enu_vel.y(), 2.0, EPS);   // north = ned_x
  EXPECT_NEAR(enu_vel.z(), 4.0, EPS);   // up = -ned_z
}

TEST(CoordinateConverter, EnuVelocityToNed_RoundTrip)
{
  Eigen::Vector3d orig_ned(2.0, 3.0, -4.0);
  Eigen::Vector3d enu = CoordinateConverter::ned_to_enu_velocity(orig_ned);
  Eigen::Vector3d back_ned = CoordinateConverter::enu_to_ned_velocity(enu);
  EXPECT_NEAR(back_ned.x(), orig_ned.x(), EPS);
  EXPECT_NEAR(back_ned.y(), orig_ned.y(), EPS);
  EXPECT_NEAR(back_ned.z(), orig_ned.z(), EPS);
}

// ── FRD ↔ FLU body frame tests ──

TEST(CoordinateConverter, FrdToFluBody_Forward)
{
  // Forward stays forward
  Eigen::Vector3d frd(1.0, 0.0, 0.0);
  Eigen::Vector3d flu = CoordinateConverter::frd_to_flu_body(frd);
  EXPECT_NEAR(flu.x(), 1.0, EPS);
  EXPECT_NEAR(flu.y(), 0.0, EPS);
  EXPECT_NEAR(flu.z(), 0.0, EPS);
}

TEST(CoordinateConverter, FrdToFluBody_Right)
{
  // Right (0,1,0) → Left (0,-1,0)
  Eigen::Vector3d frd(0.0, 1.0, 0.0);
  Eigen::Vector3d flu = CoordinateConverter::frd_to_flu_body(frd);
  EXPECT_NEAR(flu.x(), 0.0, EPS);
  EXPECT_NEAR(flu.y(), -1.0, EPS);
  EXPECT_NEAR(flu.z(), 0.0, EPS);
}

TEST(CoordinateConverter, FrdToFluBody_Down)
{
  // Down (0,0,1) → Up (0,0,-1)
  Eigen::Vector3d frd(0.0, 0.0, 1.0);
  Eigen::Vector3d flu = CoordinateConverter::frd_to_flu_body(frd);
  EXPECT_NEAR(flu.x(), 0.0, EPS);
  EXPECT_NEAR(flu.y(), 0.0, EPS);
  EXPECT_NEAR(flu.z(), -1.0, EPS);
}

TEST(CoordinateConverter, FluToFrdBody_RoundTrip)
{
  Eigen::Vector3d orig_frd(1.0, -2.0, 3.0);
  Eigen::Vector3d flu = CoordinateConverter::frd_to_flu_body(orig_frd);
  Eigen::Vector3d back_frd = CoordinateConverter::flu_to_frd_body(flu);
  EXPECT_NEAR(back_frd.x(), orig_frd.x(), EPS);
  EXPECT_NEAR(back_frd.y(), orig_frd.y(), EPS);
  EXPECT_NEAR(back_frd.z(), orig_frd.z(), EPS);
}

// ── Quaternion tests ──

TEST(CoordinateConverter, Px4QuaternionToRos_Identity)
{
  // Identity quaternion in PX4 (FRD aligned with NED, vehicle level heading north)
  Eigen::Quaterniond q_px4(1.0, 0.0, 0.0, 0.0);
  Eigen::Quaterniond q_ros = CoordinateConverter::px4_to_ros_quaternion(q_px4);

  // After conversion: identity maps to the NED→ENU rotation combined with FRD→FLU
  // q_ros = Q_NED_TO_ENU ⊗ I ⊗ Q_FRD_TO_FLU = Q_NED_TO_ENU ⊗ Q_FRD_TO_FLU
  // = [0, 0.7071, 0.7071, 0] ⊗ [0, 1, 0, 0]
  // This should produce a specific quaternion representing the combined rotation.
  // We verify by round-tripping back.
  Eigen::Quaterniond q_px4_back = CoordinateConverter::ros_to_px4_quaternion(q_ros);
  EXPECT_NEAR(q_px4_back.w(), q_px4.w(), EPS);
  EXPECT_NEAR(q_px4_back.x(), q_px4.x(), EPS);
  EXPECT_NEAR(q_px4_back.y(), q_px4.y(), EPS);
  EXPECT_NEAR(q_px4_back.z(), q_px4.z(), EPS);
}

TEST(CoordinateConverter, Px4RosQuaternion_RoundTrip)
{
  // A non-trivial PX4 attitude quaternion
  Eigen::Quaterniond q_px4(0.707, 0.0, 0.0, 0.707);  // 90° yaw right in NED
  Eigen::Quaterniond q_ros = CoordinateConverter::px4_to_ros_quaternion(q_px4);
  Eigen::Quaterniond q_px4_back = CoordinateConverter::ros_to_px4_quaternion(q_ros);

  EXPECT_NEAR(q_px4_back.w(), q_px4.w(), EPS);
  EXPECT_NEAR(q_px4_back.x(), q_px4.x(), EPS);
  EXPECT_NEAR(q_px4_back.y(), q_px4.y(), EPS);
  EXPECT_NEAR(q_px4_back.z(), q_px4.z(), EPS);
}

TEST(CoordinateConverter, GetYawFromRosQuaternion)
{
  // Identity ROS quaternion: vehicle level, heading East (ENU convention)
  // Actually let's use the quaternion after px4_to_ros conversion of identity.
  Eigen::Quaterniond q_px4_id(1.0, 0.0, 0.0, 0.0);
  Eigen::Quaterniond q_ros_id = CoordinateConverter::px4_to_ros_quaternion(q_px4_id);

  // The yaw from this quaternion should be extractable
  double yaw = CoordinateConverter::get_yaw_from_ros_quaternion(q_ros_id);
  EXPECT_TRUE(std::isfinite(yaw)) << "Yaw should be finite";
  // Yaw should be within [-π, π]
  EXPECT_GE(yaw, -M_PI - EPS);
  EXPECT_LE(yaw, M_PI + EPS);
}

// ── Convenience overload tests ──

TEST(CoordinateConverter, Px4QArrayToRosMsg)
{
  float px4_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // identity [w, x, y, z]
  auto ros_msg = CoordinateConverter::px4_q_array_to_ros_msg(px4_q);
  // The result should be a normalized quaternion
  double norm = std::sqrt(ros_msg.w * ros_msg.w + ros_msg.x * ros_msg.x +
                          ros_msg.y * ros_msg.y + ros_msg.z * ros_msg.z);
  EXPECT_NEAR(norm, 1.0, EPS);
}

// ── Validation tests ──

TEST(CoordinateConverter, IsFinite_Vector3d)
{
  Eigen::Vector3d good(1.0, 2.0, 3.0);
  EXPECT_TRUE(CoordinateConverter::is_finite(good));

  Eigen::Vector3d bad_nan(1.0, NAN, 3.0);
  EXPECT_FALSE(CoordinateConverter::is_finite(bad_nan));

  Eigen::Vector3d bad_inf(1.0, 2.0, INFINITY);
  EXPECT_FALSE(CoordinateConverter::is_finite(bad_inf));
}

TEST(CoordinateConverter, IsFinite_Quaterniond)
{
  Eigen::Quaterniond good(1.0, 0.0, 0.0, 0.0);
  EXPECT_TRUE(CoordinateConverter::is_finite(good));

  Eigen::Quaterniond bad(NAN, 0.0, 0.0, 0.0);
  EXPECT_FALSE(CoordinateConverter::is_finite(bad));
}
