#include "drone_px4_gateway/coordinate_converter.hpp"

#include <cmath>

namespace drone::px4_gateway
{

// ── Precomputed quaternions for frame conversions ──

// Rotation from NED world to ENU world:
//   rotation of π about axis [1,1,0]/√2
//   q = [cos(π/2), sin(π/2)/√2, sin(π/2)/√2, 0]
//     = [0, 0.70710678, 0.70710678, 0]
static const Eigen::Quaterniond Q_NED_TO_ENU(
  0.0,
  0.7071067811865476,
  0.7071067811865476,
  0.0);

// Rotation from FRD body to FLU body:
//   rotation of π about the X axis (forward stays forward)
//   q = [cos(π/2), sin(π/2), 0, 0]
//     = [0, 1, 0, 0]
static const Eigen::Quaterniond Q_FRD_TO_FLU(0.0, 1.0, 0.0, 0.0);

// NED → ENU position: (x, y, z) → (y, x, -z)
Eigen::Vector3d CoordinateConverter::ned_to_enu_position(const Eigen::Vector3d & ned)
{
  return {ned.y(), ned.x(), -ned.z()};
}

// NED → ENU velocity: same mapping as position
Eigen::Vector3d CoordinateConverter::ned_to_enu_velocity(const Eigen::Vector3d & ned_vel)
{
  return {ned_vel.y(), ned_vel.x(), -ned_vel.z()};
}

// ENU → NED velocity: (x, y, z)_enu → (y, x, -z)_ned
Eigen::Vector3d CoordinateConverter::enu_to_ned_velocity(const Eigen::Vector3d & enu_vel)
{
  return {enu_vel.y(), enu_vel.x(), -enu_vel.z()};
}

// FRD → FLU body: (x, y, z)_frd → (x, -y, -z)_flu
Eigen::Vector3d CoordinateConverter::frd_to_flu_body(const Eigen::Vector3d & frd)
{
  return {frd.x(), -frd.y(), -frd.z()};
}

// FLU → FRD body: same mapping (self-inverse)
Eigen::Vector3d CoordinateConverter::flu_to_frd_body(const Eigen::Vector3d & flu)
{
  return {flu.x(), -flu.y(), -flu.z()};
}

// PX4 quaternion (FRD→NED) to ROS quaternion (FLU→ENU)
// Formula: q_ros = Q_NED_TO_ENU ⊗ q_px4 ⊗ Q_FRD_TO_FLU
Eigen::Quaterniond CoordinateConverter::px4_to_ros_quaternion(
  const Eigen::Quaterniond & q_frd_to_ned)
{
  return Q_NED_TO_ENU * q_frd_to_ned * Q_FRD_TO_FLU;
}

// ROS quaternion (FLU→ENU) back to PX4 quaternion (FRD→NED)
// Inverse: q_px4 = Q_NED_TO_ENU⁻¹ ⊗ q_ros ⊗ Q_FRD_TO_FLU⁻¹
// Q_FRD_TO_FLU⁻¹ = Q_FRD_TO_FLU.conjugate()
// Q_NED_TO_ENU⁻¹ = Q_NED_TO_ENU.conjugate()
Eigen::Quaterniond CoordinateConverter::ros_to_px4_quaternion(
  const Eigen::Quaterniond & q_flu_to_enu)
{
  return Q_NED_TO_ENU.conjugate() * q_flu_to_enu * Q_FRD_TO_FLU.conjugate();
}

// Extract yaw from ROS ENU quaternion using atan2
double CoordinateConverter::get_yaw_from_ros_quaternion(const Eigen::Quaterniond & q)
{
  // yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy² + qz²))
  const double qw = q.w();
  const double qx = q.x();
  const double qy = q.y();
  const double qz = q.z();
  return std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

// ── Convenience overloads ──

geometry_msgs::msg::Quaternion CoordinateConverter::px4_q_array_to_ros_msg(
  const float px4_q[4])
{
  // PX4 stores quaternion as [w, x, y, z]
  Eigen::Quaterniond q_px4(px4_q[0], px4_q[1], px4_q[2], px4_q[3]);
  Eigen::Quaterniond q_ros = px4_to_ros_quaternion(q_px4);

  geometry_msgs::msg::Quaternion msg;
  msg.w = q_ros.w();
  msg.x = q_ros.x();
  msg.y = q_ros.y();
  msg.z = q_ros.z();
  return msg;
}

geometry_msgs::msg::Vector3 CoordinateConverter::ned_vector_to_enu_vector(
  const geometry_msgs::msg::Vector3 & ned)
{
  Eigen::Vector3d result = ned_to_enu_velocity(Eigen::Vector3d(ned.x, ned.y, ned.z));
  geometry_msgs::msg::Vector3 msg;
  msg.x = result.x();
  msg.y = result.y();
  msg.z = result.z();
  return msg;
}

geometry_msgs::msg::Point CoordinateConverter::ned_point_to_enu_point(
  const geometry_msgs::msg::Point & ned)
{
  Eigen::Vector3d result = ned_to_enu_position(Eigen::Vector3d(ned.x, ned.y, ned.z));
  geometry_msgs::msg::Point msg;
  msg.x = result.x();
  msg.y = result.y();
  msg.z = result.z();
  return msg;
}

geometry_msgs::msg::Twist CoordinateConverter::ned_twist_to_enu_twist(
  const geometry_msgs::msg::Twist & ned_twist)
{
  Eigen::Vector3d lin = ned_to_enu_velocity(
    Eigen::Vector3d(ned_twist.linear.x, ned_twist.linear.y, ned_twist.linear.z));
  // Note: angular velocity is in body frame (FRD), not world frame NED.
  // We convert FRD → FLU for angular velocity separately.
  Eigen::Vector3d ang = frd_to_flu_body(
    Eigen::Vector3d(ned_twist.angular.x, ned_twist.angular.y, ned_twist.angular.z));

  geometry_msgs::msg::Twist msg;
  msg.linear.x = lin.x();
  msg.linear.y = lin.y();
  msg.linear.z = lin.z();
  msg.angular.x = ang.x();
  msg.angular.y = ang.y();
  msg.angular.z = ang.z();
  return msg;
}

// ── Validation ──

bool CoordinateConverter::is_finite(const Eigen::Vector3d & v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

bool CoordinateConverter::is_finite(const Eigen::Quaterniond & q)
{
  return std::isfinite(q.w()) && std::isfinite(q.x()) &&
         std::isfinite(q.y()) && std::isfinite(q.z());
}

}  // namespace drone::px4_gateway
