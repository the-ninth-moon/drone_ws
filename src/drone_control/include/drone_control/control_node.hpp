#ifndef DRONE_CONTROL__CONTROL_NODE_HPP_
#define DRONE_CONTROL__CONTROL_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <drone_interfaces/msg/control_status.hpp>
#include <drone_interfaces/msg/vehicle_state.hpp>
#include <drone_interfaces/msg/velocity_command.hpp>
#include <drone_interfaces/srv/acquire_control.hpp>
#include <drone_interfaces/srv/arm.hpp>
#include <drone_interfaces/srv/release_control.hpp>
#include <drone_interfaces/srv/return_to_launch.hpp>
#include <drone_interfaces/srv/set_flight_mode.hpp>

#include <memory>
#include <mutex>

#include "drone_control/command_arbiter.hpp"
#include "drone_control/fcu_command_client.hpp"
#include "drone_control/flight_state_machine.hpp"
#include "drone_control/safety_guard.hpp"
#include "drone_control/takeoff_action_server.hpp"
#include "drone_control/land_action_server.hpp"
#include "drone_control/velocity_controller.hpp"

#include <nav_msgs/msg/odometry.hpp>

namespace drone::control
{

class ControlNode : public rclcpp::Node
{
public:
  explicit ControlNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void initialize();

private:
  // Core components (shared_ptr for action servers)
  std::shared_ptr<CommandArbiter> arbiter_;
  std::shared_ptr<FlightStateMachine> fsm_;
  std::shared_ptr<SafetyGuard> safety_;
  VelocityController velocity_ctrl_;
  std::shared_ptr<FcuCommandClient> fcu_client_;
  std::unique_ptr<TakeoffActionServer> takeoff_server_;
  std::unique_ptr<LandActionServer> land_server_;
  TelemetrySnapshot latest_telemetry_;
  float current_altitude_{0.0f};
  mutable std::mutex telemetry_mutex_;

  // Public service servers
  rclcpp::Service<drone_interfaces::srv::AcquireControl>::SharedPtr    srv_acquire_;
  rclcpp::Service<drone_interfaces::srv::ReleaseControl>::SharedPtr    srv_release_;
  rclcpp::Service<drone_interfaces::srv::Arm>::SharedPtr               srv_arm_;
  rclcpp::Service<drone_interfaces::srv::SetFlightMode>::SharedPtr     srv_mode_;
  rclcpp::Service<drone_interfaces::srv::ReturnToLaunch>::SharedPtr    srv_rtl_;

  // Status publisher + telemetry subscriber
  rclcpp::Publisher<drone_interfaces::msg::ControlStatus>::SharedPtr    pub_status_;
  rclcpp::Subscription<drone_interfaces::msg::VehicleState>::SharedPtr  sub_vehicle_state_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // Phase 5: velocity command
  rclcpp::Subscription<drone_interfaces::msg::VelocityCommand>::SharedPtr sub_velocity_command_;
  rclcpp::Publisher<drone_interfaces::msg::VelocityCommand>::SharedPtr    pub_velocity_setpoint_;
  rclcpp::TimerBase::SharedPtr velocity_watchdog_timer_;

  // Phase 6: odometry for altitude
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;

  // Service handlers
  void on_acquire_control(
    const std::shared_ptr<drone_interfaces::srv::AcquireControl::Request> req,
    std::shared_ptr<drone_interfaces::srv::AcquireControl::Response> res);
  void on_release_control(
    const std::shared_ptr<drone_interfaces::srv::ReleaseControl::Request> req,
    std::shared_ptr<drone_interfaces::srv::ReleaseControl::Response> res);
  void on_arm(
    const std::shared_ptr<drone_interfaces::srv::Arm::Request> req,
    std::shared_ptr<drone_interfaces::srv::Arm::Response> res);
  void on_set_flight_mode(
    const std::shared_ptr<drone_interfaces::srv::SetFlightMode::Request> req,
    std::shared_ptr<drone_interfaces::srv::SetFlightMode::Response> res);
  void on_return_to_launch(
    const std::shared_ptr<drone_interfaces::srv::ReturnToLaunch::Request> req,
    std::shared_ptr<drone_interfaces::srv::ReturnToLaunch::Response> res);

  void on_vehicle_state(drone_interfaces::msg::VehicleState::ConstSharedPtr msg);
  void publish_status();
  void on_velocity_command(drone_interfaces::msg::VelocityCommand::ConstSharedPtr msg);
  void check_velocity_watchdog();

  // Sync telemetry snapshot → FSM
  void sync_telemetry(const drone_interfaces::msg::VehicleState & vs);
};

}  // namespace drone::control

#endif  // DRONE_CONTROL__CONTROL_NODE_HPP_
