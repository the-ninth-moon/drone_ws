#ifndef DRONE_PX4_GATEWAY__COORDINATE_CONVERTER_HPP_
#define DRONE_PX4_GATEWAY__COORDINATE_CONVERTER_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace drone::px4_gateway
{

/**
 * @brief Static coordinate frame converters between PX4 (NED/FRD) and ROS (ENU/FLU).
 *
 * All methods are pure static functions with no ROS node dependency.
 * Uses reflection (not rotation) for axis-aligned frame conversions to avoid
 * floating-point noise on perfectly orthogonal axes.
 *
 * Conventions:
 *   PX4 world: NED  — x=North, y=East, z=Down
 *   ROS  world: ENU  — x=East,  y=North, z=Up
 *   PX4 body:  FRD  — x=Forward, y=Right, z=Down
 *   ROS  body:  FLU  — x=Forward, y=Left,  z=Up
 */
class CoordinateConverter
{
public:
  // ── NED ↔ ENU (world frame) ──

  /// @brief NED position [x=north, y=east, z=down] → ENU [x=east, y=north, z=up].
  static Eigen::Vector3d ned_to_enu_position(const Eigen::Vector3d & ned);

  /// @brief NED velocity [vx=north, vy=east, vz=down] → ENU [vx=east, vy=north, vz=up].
  static Eigen::Vector3d ned_to_enu_velocity(const Eigen::Vector3d & ned_vel);

  /// @brief ENU velocity → NED velocity (reverse of above).
  static Eigen::Vector3d enu_to_ned_velocity(const Eigen::Vector3d & enu_vel);

  // ── FRD ↔ FLU (body frame) ──

  /// @brief FRD body vector [x=forward, y=right, z=down] → FLU [x=forward, y=left, z=up].
  static Eigen::Vector3d frd_to_flu_body(const Eigen::Vector3d & frd);

  /// @brief FLU body vector → FRD body vector (same mapping — it's self-inverse).
  static Eigen::Vector3d flu_to_frd_body(const Eigen::Vector3d & flu);

  // ── Quaternion conversions ──

  /// @brief Convert PX4 quaternion (FRD→NED) to ROS quaternion (FLU→ENU).
  ///        Applies: q_ros = Q_NED_ENU ⊗ q_px4 ⊗ Q_FRD_FLU
  static Eigen::Quaterniond px4_to_ros_quaternion(const Eigen::Quaterniond & q_frd_to_ned);

  /// @brief Convert ROS quaternion (FLU→ENU) back to PX4 quaternion (FRD→NED).
  static Eigen::Quaterniond ros_to_px4_quaternion(const Eigen::Quaterniond & q_flu_to_enu);

  /// @brief Extract yaw angle [rad] from ROS ENU quaternion.
  ///        Positive = counter-clockwise about +Z (ENU up) = turning left.
  static double get_yaw_from_ros_quaternion(const Eigen::Quaterniond & q);

  // ── Convenience overloads with ROS message types ──

  /// @brief Convert PX4 float[4] quaternion (w,x,y,z) to ROS geometry_msgs::Quaternion.
  static geometry_msgs::msg::Quaternion px4_q_array_to_ros_msg(const float px4_q[4]);

  /// @brief Convert geometry_msgs::Vector3 from NED to ENU.
  static geometry_msgs::msg::Vector3 ned_vector_to_enu_vector(
    const geometry_msgs::msg::Vector3 & ned);

  /// @brief Convert geometry_msgs::Point from NED to ENU.
  static geometry_msgs::msg::Point ned_point_to_enu_point(
    const geometry_msgs::msg::Point & ned);

  /// @brief Convert geometry_msgs::Twist with NED linear velocity to ENU Twist.
  static geometry_msgs::msg::Twist ned_twist_to_enu_twist(
    const geometry_msgs::msg::Twist & ned_twist);

  // ── Validation ──

  /// @brief Check that all components of an Eigen::Vector3d are finite.
  static bool is_finite(const Eigen::Vector3d & v);

  /// @brief Check that all quaternion components are finite.
  static bool is_finite(const Eigen::Quaterniond & q);
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__COORDINATE_CONVERTER_HPP_
