#ifndef DRONE_PX4_GATEWAY__PX4_TOPIC_NAMES_HPP_
#define DRONE_PX4_GATEWAY__PX4_TOPIC_NAMES_HPP_

namespace drone::px4_gateway::topics
{

// ── PX4 telemetry subscriptions (/fmu/out/*) ──
inline constexpr const char* VEHICLE_STATUS          = "/fmu/out/vehicle_status";
inline constexpr const char* VEHICLE_ATTITUDE        = "/fmu/out/vehicle_attitude";
inline constexpr const char* VEHICLE_LOCAL_POSITION  = "/fmu/out/vehicle_local_position";
inline constexpr const char* VEHICLE_GLOBAL_POSITION = "/fmu/out/vehicle_global_position";
inline constexpr const char* VEHICLE_GPS_POSITION    = "/fmu/out/vehicle_gps_position";
inline constexpr const char* VEHICLE_ODOMETRY        = "/fmu/out/vehicle_odometry";
inline constexpr const char* SENSOR_COMBINED         = "/fmu/out/sensor_combined";
inline constexpr const char* BATTERY_STATUS          = "/fmu/out/battery_status";
inline constexpr const char* VEHICLE_LAND_DETECTED   = "/fmu/out/vehicle_land_detected";
inline constexpr const char* VEHICLE_COMMAND_ACK     = "/fmu/out/vehicle_command_ack";

// ── Internal telemetry publications (drone/internal/fcu) ──
inline constexpr const char* INTERNAL_IMU            = "/drone/internal/fcu/imu";
inline constexpr const char* INTERNAL_GPS_FIX        = "/drone/internal/fcu/gps_fix";
inline constexpr const char* INTERNAL_LOCAL_ODOMETRY = "/drone/internal/fcu/local_odometry";
inline constexpr const char* INTERNAL_BATTERY        = "/drone/internal/fcu/battery";
inline constexpr const char* INTERNAL_VEHICLE_STATE  = "/drone/internal/fcu/vehicle_state";

// ── ROS 2 frame IDs ──
inline constexpr const char* FRAME_BASE_LINK = "base_link";
inline constexpr const char* FRAME_ODOM      = "odom";
inline constexpr const char* FRAME_GPS_LINK  = "gps_link";

}  // namespace drone::px4_gateway::topics

#endif  // DRONE_PX4_GATEWAY__PX4_TOPIC_NAMES_HPP_
