#ifndef DRONE_PX4_GATEWAY__PX4_GATEWAY_NODE_HPP_
#define DRONE_PX4_GATEWAY__PX4_GATEWAY_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/vehicle_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <atomic>
#include <memory>
#include <mutex>

// PX4 message types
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

#include "drone_px4_gateway/command_ack_tracker.hpp"
#include "drone_px4_gateway/connection_monitor.hpp"
#include "drone_px4_gateway/px4_transport.hpp"
#include "drone_px4_gateway/telemetry_converter.hpp"
#include "drone_px4_gateway/timestamp_converter.hpp"
#include "drone_px4_gateway/vehicle_command_sender.hpp"
#include "drone_px4_gateway/offboard_session.hpp"

#include <drone_interfaces/msg/velocity_command.hpp>
#include <drone_interfaces/srv/fcu_arm.hpp>
#include <drone_interfaces/srv/fcu_set_mode.hpp>
#include <drone_interfaces/srv/fcu_return_to_launch.hpp>
#include <drone_interfaces/srv/fcu_takeoff.hpp>
#include <drone_interfaces/srv/fcu_land.hpp>

namespace drone::px4_gateway
{

/**
 * @brief Main gateway node: PX4 telemetry ingestion (read) + command output (write).
 *
 * Phase 2+4: Subscribes to 10 PX4 fmu/out topics, publishes telemetry on
 * drone/internal/fcu. Sends arm/mode/RTL commands to PX4 via fmu/in/vehicle_command,
 * with ACK tracking and internal service servers.
 */
class Px4GatewayNode : public rclcpp::Node
{
public:
  explicit Px4GatewayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// @brief Initialize subscriptions and publishers. Call after construction.
  void initialize();

private:
  // ── Subsystem instances ──
  std::unique_ptr<Px4Transport> transport_;
  std::shared_ptr<TimestampConverter> ts_converter_;
  std::unique_ptr<TelemetryConverter> telemetry_converter_;
  std::unique_ptr<ConnectionMonitor> connection_monitor_;
  std::unique_ptr<VehicleCommandSender> command_sender_;
  std::unique_ptr<CommandAckTracker> ack_tracker_;
  std::unique_ptr<OffboardSession> offboard_session_;

  // ── Publishers ──
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr                     pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr               pub_gps_fix_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr                   pub_local_odometry_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr            pub_battery_;
  rclcpp::Publisher<drone_interfaces::msg::VehicleState>::SharedPtr       pub_vehicle_state_;

  // ── Latest PX4 messages (mutex protected) ──
  std::mutex mutex_;

  px4_msgs::msg::VehicleStatus          latest_vehicle_status_;
  px4_msgs::msg::VehicleAttitude        latest_vehicle_attitude_;
  px4_msgs::msg::VehicleLocalPosition   latest_vehicle_local_position_;
  px4_msgs::msg::VehicleGlobalPosition  latest_vehicle_global_position_;
  px4_msgs::msg::SensorGps              latest_sensor_gps_;
  px4_msgs::msg::VehicleOdometry        latest_vehicle_odometry_;
  px4_msgs::msg::SensorCombined         latest_sensor_combined_;
  px4_msgs::msg::BatteryStatus          latest_battery_status_;
  px4_msgs::msg::VehicleLandDetected    latest_vehicle_land_detected_;
  px4_msgs::msg::VehicleCommandAck      latest_vehicle_command_ack_;

  bool has_vehicle_status_{false};
  bool has_vehicle_attitude_{false};
  bool has_vehicle_local_position_{false};
  bool has_vehicle_global_position_{false};
  bool has_sensor_gps_{false};
  bool has_vehicle_odometry_{false};
  bool has_sensor_combined_{false};
  bool has_battery_status_{false};
  bool has_vehicle_land_detected_{false};
  bool has_vehicle_command_ack_{false};

  // ── Timer for periodic VehicleState ──
  rclcpp::TimerBase::SharedPtr vehicle_state_timer_;

  // ── Counters + clock ──
  std::atomic<uint64_t> total_messages_{0};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  // ── PX4 callback methods ──
  void on_vehicle_status(px4_msgs::msg::VehicleStatus msg);
  void on_vehicle_attitude(px4_msgs::msg::VehicleAttitude msg);
  void on_vehicle_local_position(px4_msgs::msg::VehicleLocalPosition msg);
  void on_vehicle_global_position(px4_msgs::msg::VehicleGlobalPosition msg);
  void on_sensor_gps(px4_msgs::msg::SensorGps msg);
  void on_vehicle_odometry(px4_msgs::msg::VehicleOdometry msg);
  void on_sensor_combined(px4_msgs::msg::SensorCombined msg);
  void on_battery_status(px4_msgs::msg::BatteryStatus msg);
  void on_vehicle_land_detected(px4_msgs::msg::VehicleLandDetected msg);
  void on_vehicle_command_ack(px4_msgs::msg::VehicleCommandAck msg);

  // ── Timer callback ──
  void publish_vehicle_state();

  // ── Setup ──
  void declare_parameters();
  void setup_publishers();

  // ── Helpers for combined publishing ──
  void try_publish_imu();
  void try_publish_odometry();

  // ── Phase 4: Internal control service servers ──
  rclcpp::Service<drone_interfaces::srv::FcuArm>::SharedPtr             srv_arm_;
  rclcpp::Service<drone_interfaces::srv::FcuSetMode>::SharedPtr         srv_set_mode_;
  rclcpp::Service<drone_interfaces::srv::FcuReturnToLaunch>::SharedPtr  srv_rtl_;
  rclcpp::Service<drone_interfaces::srv::FcuTakeoff>::SharedPtr          srv_takeoff_;
  rclcpp::Service<drone_interfaces::srv::FcuLand>::SharedPtr             srv_land_;
  rclcpp::TimerBase::SharedPtr ack_timeout_timer_;

  // Phase 5: velocity setpoint subscription
  rclcpp::Subscription<drone_interfaces::msg::VelocityCommand>::SharedPtr sub_velocity_setpoint_;

  void setup_internal_services();
  void setup_velocity_subscriber();

  void on_arm_request(
    const std::shared_ptr<drone_interfaces::srv::FcuArm::Request> request,
    std::shared_ptr<drone_interfaces::srv::FcuArm::Response> response);
  void on_set_mode_request(
    const std::shared_ptr<drone_interfaces::srv::FcuSetMode::Request> request,
    std::shared_ptr<drone_interfaces::srv::FcuSetMode::Response> response);
  void on_rtl_request(
    const std::shared_ptr<drone_interfaces::srv::FcuReturnToLaunch::Request> request,
    std::shared_ptr<drone_interfaces::srv::FcuReturnToLaunch::Response> response);
  void on_takeoff_request(
    const std::shared_ptr<drone_interfaces::srv::FcuTakeoff::Request> request,
    std::shared_ptr<drone_interfaces::srv::FcuTakeoff::Response> response);
  void on_land_request(
    const std::shared_ptr<drone_interfaces::srv::FcuLand::Request> request,
    std::shared_ptr<drone_interfaces::srv::FcuLand::Response> response);

  /// Convert semantic mode string to PX4 nav_state integer.
  static bool semantic_mode_to_nav_state(const std::string & mode, uint8_t & nav_state);
};

}  // namespace drone::px4_gateway

#endif  // DRONE_PX4_GATEWAY__PX4_GATEWAY_NODE_HPP_
