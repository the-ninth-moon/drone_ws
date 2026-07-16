#ifndef DRONE_PX4_GATEWAY__PX4_TRANSPORT_HPP_
#define DRONE_PX4_GATEWAY__PX4_TRANSPORT_HPP_

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_global_position.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <atomic>
#include <functional>
#include <memory>

namespace drone::px4_gateway
{

// ── Callback type aliases ──
using VehicleStatusCb       = std::function<void(const px4_msgs::msg::VehicleStatus &)>;
using VehicleAttitudeCb     = std::function<void(const px4_msgs::msg::VehicleAttitude &)>;
using VehicleLocalPosCb     = std::function<void(const px4_msgs::msg::VehicleLocalPosition &)>;
using VehicleGlobalPosCb    = std::function<void(const px4_msgs::msg::VehicleGlobalPosition &)>;
using SensorGpsCb           = std::function<void(const px4_msgs::msg::SensorGps &)>;
using VehicleOdometryCb     = std::function<void(const px4_msgs::msg::VehicleOdometry &)>;
using SensorCombinedCb      = std::function<void(const px4_msgs::msg::SensorCombined &)>;
using BatteryStatusCb       = std::function<void(const px4_msgs::msg::BatteryStatus &)>;
using VehicleLandDetectedCb = std::function<void(const px4_msgs::msg::VehicleLandDetected &)>;
using VehicleCommandAckCb   = std::function<void(const px4_msgs::msg::VehicleCommandAck &)>;

/**
 * @brief Manages all PX4 fmu/out telemetry subscriptions with BestEffort QoS.
 *
 * Phase 2: read-only. Only outbound PX4 telemetry topics are subscribed.
 * Each callback is registered externally (set_xxx_callback) to decouple
 * transport from conversion logic.
 */
class Px4Transport
{
public:
  explicit Px4Transport(rclcpp::Node & node);

  // ── Callback registration ──
  void set_vehicle_status_callback(VehicleStatusCb cb);
  void set_vehicle_attitude_callback(VehicleAttitudeCb cb);
  void set_vehicle_local_position_callback(VehicleLocalPosCb cb);
  void set_vehicle_global_position_callback(VehicleGlobalPosCb cb);
  void set_sensor_gps_callback(SensorGpsCb cb);
  void set_vehicle_odometry_callback(VehicleOdometryCb cb);
  void set_sensor_combined_callback(SensorCombinedCb cb);
  void set_battery_status_callback(BatteryStatusCb cb);
  void set_vehicle_land_detected_callback(VehicleLandDetectedCb cb);
  void set_vehicle_command_ack_callback(VehicleCommandAckCb cb);

  /// @brief Total number of messages received across all subscriptions.
  uint64_t message_count() const { return message_count_; }

private:
  /// @brief Build BestEffort + TransientLocal QoS to match PX4 output.
  static rclcpp::QoS px4_qos();

  rclcpp::Node & node_;

  // Subscription handles
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr        sub_vehicle_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr      sub_vehicle_attitude_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_vehicle_local_position_;
  rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr sub_vehicle_global_position_;
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr            sub_sensor_gps_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr      sub_vehicle_odometry_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr       sub_sensor_combined_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr        sub_battery_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr  sub_vehicle_land_detected_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr    sub_vehicle_command_ack_;

  // Callback storage
  VehicleStatusCb       vehicle_status_cb_;
  VehicleAttitudeCb     vehicle_attitude_cb_;
  VehicleLocalPosCb     vehicle_local_position_cb_;
  VehicleGlobalPosCb    vehicle_global_position_cb_;
  SensorGpsCb           sensor_gps_cb_;
  VehicleOdometryCb     vehicle_odometry_cb_;
  SensorCombinedCb      sensor_combined_cb_;
  BatteryStatusCb       battery_status_cb_;
  VehicleLandDetectedCb vehicle_land_detected_cb_;
  VehicleCommandAckCb   vehicle_command_ack_cb_;

  std::atomic<uint64_t> message_count_{0};
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__PX4_TRANSPORT_HPP_
