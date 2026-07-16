#include "drone_px4_gateway/px4_transport.hpp"
#include "drone_px4_gateway/px4_topic_names.hpp"

#include <utility>

namespace drone::px4_gateway
{

using namespace topics;

rclcpp::QoS Px4Transport::px4_qos()
{
  // MUST match PX4 uXRCE-DDS output: BestEffort + TransientLocal
  return rclcpp::QoS(5).best_effort().transient_local().keep_last(5);
}

Px4Transport::Px4Transport(rclcpp::Node & node)
  : node_(node)
{
  auto qos = px4_qos();

  sub_vehicle_status_ = node_.create_subscription<px4_msgs::msg::VehicleStatus>(
    VEHICLE_STATUS, qos,
    [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_status_cb_) vehicle_status_cb_(*msg);
    });

  sub_vehicle_attitude_ = node_.create_subscription<px4_msgs::msg::VehicleAttitude>(
    VEHICLE_ATTITUDE, qos,
    [this](px4_msgs::msg::VehicleAttitude::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_attitude_cb_) vehicle_attitude_cb_(*msg);
    });

  sub_vehicle_local_position_ = node_.create_subscription<px4_msgs::msg::VehicleLocalPosition>(
    VEHICLE_LOCAL_POSITION, qos,
    [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_local_position_cb_) vehicle_local_position_cb_(*msg);
    });

  sub_vehicle_global_position_ = node_.create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
    VEHICLE_GLOBAL_POSITION, qos,
    [this](px4_msgs::msg::VehicleGlobalPosition::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_global_position_cb_) vehicle_global_position_cb_(*msg);
    });

  sub_sensor_gps_ = node_.create_subscription<px4_msgs::msg::SensorGps>(
    VEHICLE_GPS_POSITION, qos,
    [this](px4_msgs::msg::SensorGps::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (sensor_gps_cb_) sensor_gps_cb_(*msg);
    });

  sub_vehicle_odometry_ = node_.create_subscription<px4_msgs::msg::VehicleOdometry>(
    VEHICLE_ODOMETRY, qos,
    [this](px4_msgs::msg::VehicleOdometry::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_odometry_cb_) vehicle_odometry_cb_(*msg);
    });

  sub_sensor_combined_ = node_.create_subscription<px4_msgs::msg::SensorCombined>(
    SENSOR_COMBINED, qos,
    [this](px4_msgs::msg::SensorCombined::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (sensor_combined_cb_) sensor_combined_cb_(*msg);
    });

  sub_battery_status_ = node_.create_subscription<px4_msgs::msg::BatteryStatus>(
    BATTERY_STATUS, qos,
    [this](px4_msgs::msg::BatteryStatus::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (battery_status_cb_) battery_status_cb_(*msg);
    });

  sub_vehicle_land_detected_ = node_.create_subscription<px4_msgs::msg::VehicleLandDetected>(
    VEHICLE_LAND_DETECTED, qos,
    [this](px4_msgs::msg::VehicleLandDetected::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_land_detected_cb_) vehicle_land_detected_cb_(*msg);
    });

  sub_vehicle_command_ack_ = node_.create_subscription<px4_msgs::msg::VehicleCommandAck>(
    VEHICLE_COMMAND_ACK, qos,
    [this](px4_msgs::msg::VehicleCommandAck::ConstSharedPtr msg) {
      message_count_.fetch_add(1, std::memory_order_relaxed);
      if (vehicle_command_ack_cb_) vehicle_command_ack_cb_(*msg);
    });
}

// ── Callback setters ──
void Px4Transport::set_vehicle_status_callback(VehicleStatusCb cb)
  { vehicle_status_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_attitude_callback(VehicleAttitudeCb cb)
  { vehicle_attitude_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_local_position_callback(VehicleLocalPosCb cb)
  { vehicle_local_position_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_global_position_callback(VehicleGlobalPosCb cb)
  { vehicle_global_position_cb_ = std::move(cb); }
void Px4Transport::set_sensor_gps_callback(SensorGpsCb cb)
  { sensor_gps_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_odometry_callback(VehicleOdometryCb cb)
  { vehicle_odometry_cb_ = std::move(cb); }
void Px4Transport::set_sensor_combined_callback(SensorCombinedCb cb)
  { sensor_combined_cb_ = std::move(cb); }
void Px4Transport::set_battery_status_callback(BatteryStatusCb cb)
  { battery_status_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_land_detected_callback(VehicleLandDetectedCb cb)
  { vehicle_land_detected_cb_ = std::move(cb); }
void Px4Transport::set_vehicle_command_ack_callback(VehicleCommandAckCb cb)
  { vehicle_command_ack_cb_ = std::move(cb); }

}  // namespace drone::px4_gateway
