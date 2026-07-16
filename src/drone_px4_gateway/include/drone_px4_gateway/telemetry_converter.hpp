#ifndef DRONE_PX4_GATEWAY__TELEMETRY_CONVERTER_HPP_
#define DRONE_PX4_GATEWAY__TELEMETRY_CONVERTER_HPP_

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <drone_interfaces/msg/vehicle_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <memory>

namespace drone::px4_gateway
{

// Forward declaration
class TimestampConverter;

/**
 * @brief Converts PX4 uORB messages to ROS 2 standard and custom messages.
 *
 * All coordinate conversions (NED→ENU, FRD→FLU, quaternion swizzle) and
 * timestamp conversions happen here. Output is ready-to-use ROS messages
 * for drone/internal/fcu topics.
 */
class TelemetryConverter
{
public:
  explicit TelemetryConverter(std::shared_ptr<TimestampConverter> ts_converter);

  /// Convert VehicleStatus + VehicleLandDetected → VehicleState aggregate.
  /// @param gps_valid Whether GPS has at least a 2D fix.
  /// @param position_valid Whether local position XY and Z are valid.
  /// @param velocity_valid Whether local velocity XY and Z are valid.
  drone_interfaces::msg::VehicleState convert_vehicle_status(
    const px4_msgs::msg::VehicleStatus & status,
    const px4_msgs::msg::VehicleLandDetected & land_detected,
    bool gps_valid,
    bool position_valid,
    bool velocity_valid);

  /// Convert SensorCombined + VehicleAttitude → sensor_msgs::Imu.
  sensor_msgs::msg::Imu convert_imu(
    const px4_msgs::msg::SensorCombined & sensor,
    const px4_msgs::msg::VehicleAttitude & attitude);

  /// Convert SensorGps → sensor_msgs::NavSatFix.
  sensor_msgs::msg::NavSatFix convert_gps_fix(
    const px4_msgs::msg::SensorGps & gps);

  /// Convert VehicleLocalPosition + VehicleAttitude → nav_msgs::Odometry.
  nav_msgs::msg::Odometry convert_local_odometry(
    const px4_msgs::msg::VehicleLocalPosition & local_pos,
    const px4_msgs::msg::VehicleAttitude & attitude);

  /// Convert BatteryStatus → sensor_msgs::BatteryState.
  sensor_msgs::msg::BatteryState convert_battery(
    const px4_msgs::msg::BatteryStatus & battery);

private:
  std::shared_ptr<TimestampConverter> ts_converter_;

  /// Map PX4 nav_state integer to human-readable flight mode string.
  static const char * nav_state_to_string(uint8_t nav_state);

  /// Map PX4 arming_state integer to system status string.
  static const char * arming_state_to_system_status(uint8_t arming_state);

  /// Derive landed_state enum from VehicleLandDetected fields.
  static uint8_t derive_landed_state(const px4_msgs::msg::VehicleLandDetected & ld);
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__TELEMETRY_CONVERTER_HPP_
