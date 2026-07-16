#include "drone_px4_gateway/telemetry_converter.hpp"
#include "drone_px4_gateway/coordinate_converter.hpp"
#include "drone_px4_gateway/px4_topic_names.hpp"
#include "drone_px4_gateway/timestamp_converter.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace drone::px4_gateway
{

using namespace topics;

// ── Helper: map PX4 nav_state → flight mode string ──
const char * TelemetryConverter::nav_state_to_string(uint8_t nav_state)
{
  switch (nav_state) {
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MANUAL:     return "MANUAL";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ALTCTL:     return "ALTCTL";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL:     return "POSCTL";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION:  return "AUTO_MISSION";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER:   return "AUTO_LOITER";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL:      return "AUTO_RTL";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ACRO:          return "ACRO";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD:      return "OFFBOARD";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_STAB:          return "STAB";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF:  return "AUTO_TAKEOFF";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND:     return "AUTO_LAND";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_FOLLOW_TARGET: return "AUTO_FOLLOW";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_PRECLAND: return "AUTO_PRECLAND";
    case px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ORBIT:         return "ORBIT";
    default: return "UNKNOWN";
  }
}

// ── Helper: map arming_state → system status string ──
const char * TelemetryConverter::arming_state_to_system_status(uint8_t arming_state)
{
  switch (arming_state) {
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED:       return "ARMED";
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_STANDBY:     return "STANDBY";
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_STANDBY_ERROR: return "STANDBY_ERROR";
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_SHUTDOWN:    return "SHUTDOWN";
    case px4_msgs::msg::VehicleStatus::ARMING_STATE_IN_AIR_RESTORE: return "IN_AIR_RESTORE";
    default: return "UNKNOWN";
  }
}

// ── Helper: derive landed_state ──
uint8_t TelemetryConverter::derive_landed_state(
  const px4_msgs::msg::VehicleLandDetected & ld)
{
  if (ld.landed)       return drone_interfaces::msg::VehicleState::LANDED_ON_GROUND;
  if (ld.freefall)     return drone_interfaces::msg::VehicleState::LANDED_IN_AIR;
  if (ld.maybe_landed) return drone_interfaces::msg::VehicleState::LANDED_LANDING;
  return drone_interfaces::msg::VehicleState::LANDED_IN_AIR;
}

// ── Constructor ──
TelemetryConverter::TelemetryConverter(
  std::shared_ptr<TimestampConverter> ts_converter)
  : ts_converter_(std::move(ts_converter))
{
}

// ── convert_vehicle_status ──
drone_interfaces::msg::VehicleState TelemetryConverter::convert_vehicle_status(
  const px4_msgs::msg::VehicleStatus & status,
  const px4_msgs::msg::VehicleLandDetected & land_detected,
  bool gps_valid, bool position_valid, bool velocity_valid)
{
  drone_interfaces::msg::VehicleState state;

  state.header.stamp = ts_converter_->px4_to_ros_time(status.timestamp);
  state.header.frame_id = "";

  state.landed_state   = derive_landed_state(land_detected);
  state.armed          = (status.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
  state.offboard       = (status.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD);
  state.failsafe       = status.failsafe;
  state.position_valid = position_valid;
  state.velocity_valid = velocity_valid;
  state.gps_valid      = gps_valid;
  state.flight_mode    = nav_state_to_string(status.nav_state);
  state.system_status  = arming_state_to_system_status(status.arming_state);
  state.last_heartbeat = state.header.stamp;

  // connected is set later by ConnectionMonitor
  state.connected = false;

  return state;
}

// ── convert_imu ──
sensor_msgs::msg::Imu TelemetryConverter::convert_imu(
  const px4_msgs::msg::SensorCombined & sensor,
  const px4_msgs::msg::VehicleAttitude & attitude)
{
  sensor_msgs::msg::Imu imu;

  imu.header.stamp = ts_converter_->px4_to_ros_time(sensor.timestamp);
  imu.header.frame_id = FRAME_BASE_LINK;

  // Convert orientation: FRD→NED → FLU→ENU
  imu.orientation = CoordinateConverter::px4_q_array_to_ros_msg(attitude.q.data());

  // Orientation covariance: -1 = unknown (all zeros = unknown per REP-145)
  std::fill(std::begin(imu.orientation_covariance), std::end(imu.orientation_covariance), 0.0);
  imu.orientation_covariance[0] = -1.0;

  // Angular velocity: FRD body → FLU body
  auto gyro_flu = CoordinateConverter::frd_to_flu_body(
    Eigen::Vector3d(sensor.gyro_rad[0], sensor.gyro_rad[1], sensor.gyro_rad[2]));
  imu.angular_velocity.x = gyro_flu.x();
  imu.angular_velocity.y = gyro_flu.y();
  imu.angular_velocity.z = gyro_flu.z();

  // Angular velocity covariance
  std::fill(std::begin(imu.angular_velocity_covariance),
            std::end(imu.angular_velocity_covariance), 0.0);
  imu.angular_velocity_covariance[0] = -1.0;

  // Linear acceleration: FRD body → FLU body
  auto accel_flu = CoordinateConverter::frd_to_flu_body(
    Eigen::Vector3d(sensor.accelerometer_m_s2[0],
                    sensor.accelerometer_m_s2[1],
                    sensor.accelerometer_m_s2[2]));
  imu.linear_acceleration.x = accel_flu.x();
  imu.linear_acceleration.y = accel_flu.y();
  imu.linear_acceleration.z = accel_flu.z();

  // Linear acceleration covariance
  std::fill(std::begin(imu.linear_acceleration_covariance),
            std::end(imu.linear_acceleration_covariance), 0.0);
  imu.linear_acceleration_covariance[0] = -1.0;

  return imu;
}

// ── convert_gps_fix ──
sensor_msgs::msg::NavSatFix TelemetryConverter::convert_gps_fix(
  const px4_msgs::msg::SensorGps & gps)
{
  sensor_msgs::msg::NavSatFix fix;

  fix.header.stamp = ts_converter_->px4_to_ros_time(gps.timestamp);
  fix.header.frame_id = FRAME_GPS_LINK;

  // PX4 stores lat/lon in 1e-7 degrees (int32)
  fix.latitude  = static_cast<double>(gps.lat) * 1e-7;
  fix.longitude = static_cast<double>(gps.lon) * 1e-7;
  // PX4 stores altitude in millimeters (int32)
  fix.altitude  = static_cast<double>(gps.alt) * 1e-3;

  // Map fix_type: 0-1 = no fix, 2 = 2D, ≥3 = 3D
  if (gps.fix_type >= 3) {
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  } else if (gps.fix_type == 2) {
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  } else {
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  }
  fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

  // Position covariance: ENU ordering (East, North, Up)
  std::fill(std::begin(fix.position_covariance), std::end(fix.position_covariance), 0.0);
  if (gps.eph > 0.0f && gps.epv > 0.0f) {
    fix.position_covariance[0] = static_cast<double>(gps.eph * gps.eph);  // East variance
    fix.position_covariance[4] = static_cast<double>(gps.eph * gps.eph);  // North variance
    fix.position_covariance[8] = static_cast<double>(gps.epv * gps.epv);  // Up variance
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  } else {
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }

  return fix;
}

// ── convert_local_odometry ──
nav_msgs::msg::Odometry TelemetryConverter::convert_local_odometry(
  const px4_msgs::msg::VehicleLocalPosition & local_pos,
  const px4_msgs::msg::VehicleAttitude & attitude)
{
  nav_msgs::msg::Odometry odom;

  odom.header.stamp = ts_converter_->px4_to_ros_time(local_pos.timestamp);
  odom.header.frame_id = FRAME_ODOM;
  odom.child_frame_id  = FRAME_BASE_LINK;

  // Position: NED → ENU
  auto pos_enu = CoordinateConverter::ned_to_enu_position(
    Eigen::Vector3d(local_pos.x, local_pos.y, local_pos.z));
  odom.pose.pose.position.x = pos_enu.x();
  odom.pose.pose.position.y = pos_enu.y();
  odom.pose.pose.position.z = pos_enu.z();

  // Orientation: FRD→NED → FLU→ENU
  odom.pose.pose.orientation = CoordinateConverter::px4_q_array_to_ros_msg(attitude.q.data());

  // Position covariance: populate diagonal from EPH, EPV; ENU order
  std::fill(std::begin(odom.pose.covariance), std::end(odom.pose.covariance), 0.0);
  if (local_pos.eph > 0.0f && local_pos.epv > 0.0f) {
    const double eph = local_pos.eph;
    const double epv = local_pos.epv;
    // For ENU: East variance [0], North variance [7], Up variance [14]
    // 6x6 matrix in row-major order; pose is first 3x3 diagonal
    odom.pose.covariance[0]  = eph * eph;             // X (East)
    odom.pose.covariance[7]  = eph * eph;             // Y (North)
    odom.pose.covariance[14] = static_cast<double>(epv * epv);  // Z (Up)
  }

  // Velocity: NED → ENU
  auto vel_enu = CoordinateConverter::ned_to_enu_velocity(
    Eigen::Vector3d(local_pos.vx, local_pos.vy, local_pos.vz));
  odom.twist.twist.linear.x = vel_enu.x();
  odom.twist.twist.linear.y = vel_enu.y();
  odom.twist.twist.linear.z = vel_enu.z();

  // Velocity covariance
  std::fill(std::begin(odom.twist.covariance), std::end(odom.twist.covariance), 0.0);
  if (local_pos.evh > 0.0f && local_pos.evv > 0.0f) {
    const double evh = local_pos.evh;
    const double evv = local_pos.evv;
    odom.twist.covariance[0]  = evh * evh;              // X (East) vel
    odom.twist.covariance[7]  = evh * evh;              // Y (North) vel
    odom.twist.covariance[14] = static_cast<double>(evv * evv);  // Z (Up) vel
  }

  return odom;
}

// ── convert_battery ──
sensor_msgs::msg::BatteryState TelemetryConverter::convert_battery(
  const px4_msgs::msg::BatteryStatus & battery)
{
  sensor_msgs::msg::BatteryState state;

  state.header.stamp = ts_converter_->px4_to_ros_time(battery.timestamp);
  state.header.frame_id = "";

  state.voltage    = battery.voltage_v;
  state.temperature = (std::isfinite(battery.temperature) && battery.temperature > -100.0f)
                      ? battery.temperature : std::numeric_limits<float>::quiet_NaN();
  state.current    = (battery.current_a >= 0.0f) ? battery.current_a
                                                  : std::numeric_limits<float>::quiet_NaN();
  state.charge     = std::numeric_limits<float>::quiet_NaN();
  state.capacity   = (battery.capacity > 0) ? static_cast<float>(battery.capacity)
                                             : std::numeric_limits<float>::quiet_NaN();
  state.design_capacity = std::numeric_limits<float>::quiet_NaN();
  state.percentage = (battery.remaining >= 0.0f) ? battery.remaining
                                                  : std::numeric_limits<float>::quiet_NaN();

  // Power supply status
  if (!battery.connected) {
    state.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  } else if (battery.warning == px4_msgs::msg::BatteryStatus::BATTERY_WARNING_NONE) {
    state.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  } else {
    state.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  }

  // Health
  switch (battery.warning) {
    case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_NONE:
      state.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
      break;
    case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_CRITICAL:
    case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_EMERGENCY:
    case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_FAILED:
      state.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD;
      break;
    case px4_msgs::msg::BatteryStatus::BATTERY_WARNING_LOW:
      state.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_OVERHEAT;
      break;
    default:
      state.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
      break;
  }

  state.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
  state.present = battery.connected;

  // Cell voltages
  state.cell_voltage.reserve(battery.cell_count);
  for (uint8_t i = 0; i < battery.cell_count && i < 14; ++i) {
    if (battery.voltage_cell_v[i] > 0.001f) {
      state.cell_voltage.push_back(battery.voltage_cell_v[i]);
    }
  }

  state.location = "";
  state.serial_number = "";

  return state;
}

}  // namespace drone::px4_gateway
