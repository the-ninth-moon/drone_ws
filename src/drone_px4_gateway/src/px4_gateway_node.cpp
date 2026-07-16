#include "drone_px4_gateway/px4_gateway_node.hpp"
#include "drone_px4_gateway/px4_topic_names.hpp"

namespace drone::px4_gateway
{

using namespace topics;

Px4GatewayNode::Px4GatewayNode(const rclcpp::NodeOptions & options)
  : Node("px4_gateway_node", options)
{
}

void Px4GatewayNode::declare_parameters()
{
  declare_parameter("vehicle_state_rate_hz", 10.0);
}

void Px4GatewayNode::setup_publishers()
{
  // Internal topics: Reliable+TransientLocal for guaranteed delivery + late-joiner support
  auto internal_qos = rclcpp::QoS(5).reliable().transient_local();
  pub_imu_ = create_publisher<sensor_msgs::msg::Imu>(
    INTERNAL_IMU, internal_qos);
  pub_gps_fix_ = create_publisher<sensor_msgs::msg::NavSatFix>(
    INTERNAL_GPS_FIX, internal_qos);
  pub_local_odometry_ = create_publisher<nav_msgs::msg::Odometry>(
    INTERNAL_LOCAL_ODOMETRY, internal_qos);
  pub_battery_ = create_publisher<sensor_msgs::msg::BatteryState>(
    INTERNAL_BATTERY, internal_qos);

  // VehicleState: Reliable + TransientLocal (aggregate with connection info)
  pub_vehicle_state_ = create_publisher<drone_interfaces::msg::VehicleState>(
    INTERNAL_VEHICLE_STATE,
    rclcpp::QoS(1).reliable().transient_local());
}

void Px4GatewayNode::initialize()
{
  declare_parameters();
  setup_publishers();

  // Create subsystems
  ts_converter_ = std::make_shared<TimestampConverter>(this);
  telemetry_converter_ = std::make_unique<TelemetryConverter>(ts_converter_);
  connection_monitor_ = std::make_unique<ConnectionMonitor>(*this);
  transport_ = std::make_unique<Px4Transport>(*this);
  command_sender_ = std::make_unique<VehicleCommandSender>(*this);
  ack_tracker_ = std::make_unique<CommandAckTracker>(*this);
  offboard_session_ = std::make_unique<OffboardSession>(*this, *command_sender_);

  // Phase 4: internal service servers for drone_control
  setup_internal_services();

  // Phase 5: velocity setpoint subscriber
  setup_velocity_subscriber();

  // Wire PX4 callbacks
  transport_->set_vehicle_status_callback(
    [this](const px4_msgs::msg::VehicleStatus & m) { on_vehicle_status(m); });
  transport_->set_vehicle_attitude_callback(
    [this](const px4_msgs::msg::VehicleAttitude & m) { on_vehicle_attitude(m); });
  transport_->set_vehicle_local_position_callback(
    [this](const px4_msgs::msg::VehicleLocalPosition & m) { on_vehicle_local_position(m); });
  transport_->set_vehicle_global_position_callback(
    [this](const px4_msgs::msg::VehicleGlobalPosition & m) { on_vehicle_global_position(m); });
  transport_->set_sensor_gps_callback(
    [this](const px4_msgs::msg::SensorGps & m) { on_sensor_gps(m); });
  transport_->set_vehicle_odometry_callback(
    [this](const px4_msgs::msg::VehicleOdometry & m) { on_vehicle_odometry(m); });
  transport_->set_sensor_combined_callback(
    [this](const px4_msgs::msg::SensorCombined & m) { on_sensor_combined(m); });
  transport_->set_battery_status_callback(
    [this](const px4_msgs::msg::BatteryStatus & m) { on_battery_status(m); });
  transport_->set_vehicle_land_detected_callback(
    [this](const px4_msgs::msg::VehicleLandDetected & m) { on_vehicle_land_detected(m); });
  transport_->set_vehicle_command_ack_callback(
    [this](const px4_msgs::msg::VehicleCommandAck & m) { on_vehicle_command_ack(m); });

  // Periodic VehicleState timer
  const double rate_hz = get_parameter("vehicle_state_rate_hz").as_double();
  vehicle_state_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate_hz),
    [this]() { publish_vehicle_state(); });

  RCLCPP_INFO(get_logger(),
    "PX4 Gateway Node initialized. Subscribing to %d fmu/out topics.",
    10);
}

// ── PX4 callbacks ──

void Px4GatewayNode::on_vehicle_status(px4_msgs::msg::VehicleStatus msg)
{
  connection_monitor_->record_arrival(VEHICLE_STATUS);
  command_sender_->update_px4_timestamp(msg.timestamp);
  offboard_session_->update_px4_timestamp(msg.timestamp);
  if (connection_monitor_->check_restart(msg.timestamp)) {
    ack_tracker_->reset();
  }
  offboard_session_->on_offboard_status(
    msg.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_status_ = std::move(msg);
  has_vehicle_status_ = true;
}

void Px4GatewayNode::on_vehicle_attitude(px4_msgs::msg::VehicleAttitude msg)
{
  connection_monitor_->record_arrival(VEHICLE_ATTITUDE);
  connection_monitor_->check_restart(msg.timestamp);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_attitude_ = std::move(msg);
  has_vehicle_attitude_ = true;
}

void Px4GatewayNode::on_vehicle_local_position(px4_msgs::msg::VehicleLocalPosition msg)
{
  connection_monitor_->record_arrival(VEHICLE_LOCAL_POSITION);
  command_sender_->update_px4_timestamp(msg.timestamp);
  offboard_session_->update_px4_timestamp(msg.timestamp);
  connection_monitor_->check_restart(msg.timestamp);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_vehicle_local_position_ = std::move(msg);
    has_vehicle_local_position_ = true;
  }
  try_publish_odometry();
}

void Px4GatewayNode::on_vehicle_global_position(px4_msgs::msg::VehicleGlobalPosition msg)
{
  connection_monitor_->record_arrival(VEHICLE_GLOBAL_POSITION);
  connection_monitor_->check_restart(msg.timestamp);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_global_position_ = std::move(msg);
  has_vehicle_global_position_ = true;
}

void Px4GatewayNode::on_sensor_gps(px4_msgs::msg::SensorGps msg)
{
  connection_monitor_->record_arrival(VEHICLE_GPS_POSITION);
  connection_monitor_->check_restart(msg.timestamp);

  // GPS is a direct 1:1 conversion — publish immediately
  auto fix = telemetry_converter_->convert_gps_fix(msg);
  pub_gps_fix_->publish(std::move(fix));

  std::lock_guard<std::mutex> lock(mutex_);
  latest_sensor_gps_ = std::move(msg);
  has_sensor_gps_ = true;
}

void Px4GatewayNode::on_vehicle_odometry(px4_msgs::msg::VehicleOdometry msg)
{
  connection_monitor_->record_arrival(VEHICLE_ODOMETRY);
  connection_monitor_->check_restart(msg.timestamp);
  // Note: custom odometry publication uses local_position + attitude;
  // PX4 vehicle_odometry is stored for reference only.

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_odometry_ = std::move(msg);
  has_vehicle_odometry_ = true;
}

void Px4GatewayNode::on_sensor_combined(px4_msgs::msg::SensorCombined msg)
{
  connection_monitor_->record_arrival(SENSOR_COMBINED);
  connection_monitor_->check_restart(msg.timestamp);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_sensor_combined_ = std::move(msg);
    has_sensor_combined_ = true;
  }
  try_publish_imu();
}

void Px4GatewayNode::on_battery_status(px4_msgs::msg::BatteryStatus msg)
{
  connection_monitor_->record_arrival(BATTERY_STATUS);
  connection_monitor_->check_restart(msg.timestamp);

  auto state = telemetry_converter_->convert_battery(msg);
  pub_battery_->publish(std::move(state));

  std::lock_guard<std::mutex> lock(mutex_);
  latest_battery_status_ = std::move(msg);
  has_battery_status_ = true;
}

void Px4GatewayNode::on_vehicle_land_detected(px4_msgs::msg::VehicleLandDetected msg)
{
  connection_monitor_->record_arrival(VEHICLE_LAND_DETECTED);
  connection_monitor_->check_restart(msg.timestamp);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_land_detected_ = std::move(msg);
  has_vehicle_land_detected_ = true;
}

void Px4GatewayNode::on_vehicle_command_ack(px4_msgs::msg::VehicleCommandAck msg)
{
  connection_monitor_->record_arrival(VEHICLE_COMMAND_ACK);
  connection_monitor_->check_restart(msg.timestamp);

  // Forward to ACK tracker for pending command matching
  ack_tracker_->on_ack(msg);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_vehicle_command_ack_ = std::move(msg);
  has_vehicle_command_ack_ = true;
}

// ── Phase 4: Internal control service implementations ──

bool Px4GatewayNode::semantic_mode_to_nav_state(
  const std::string & mode, uint8_t & nav_state)
{
  if (mode == "MANUAL") {
    nav_state = 1;  // PX4_CUSTOM_MAIN_MODE_MANUAL
  } else if (mode == "HOLD") {
    nav_state = 4;  // PX4_CUSTOM_MAIN_MODE_AUTO
  } else if (mode == "EXTERNAL_CONTROL") {
    nav_state = 6;  // PX4_CUSTOM_MAIN_MODE_OFFBOARD
  } else {
    return false;
  }
  return true;
}

void Px4GatewayNode::setup_internal_services()
{
  using FcuArm = drone_interfaces::srv::FcuArm;
  using FcuSetMode = drone_interfaces::srv::FcuSetMode;
  using FcuRtl = drone_interfaces::srv::FcuReturnToLaunch;

  srv_arm_ = create_service<FcuArm>(
    "/drone/internal/fcu/arm",
    [this](const std::shared_ptr<FcuArm::Request> req,
           std::shared_ptr<FcuArm::Response> res) { on_arm_request(req, res); });

  srv_set_mode_ = create_service<FcuSetMode>(
    "/drone/internal/fcu/set_mode",
    [this](const std::shared_ptr<FcuSetMode::Request> req,
           std::shared_ptr<FcuSetMode::Response> res) { on_set_mode_request(req, res); });

  srv_rtl_ = create_service<FcuRtl>(
    "/drone/internal/fcu/rtl",
    [this](const std::shared_ptr<FcuRtl::Request> req,
           std::shared_ptr<FcuRtl::Response> res) { on_rtl_request(req, res); });

  using FcuTakeoff = drone_interfaces::srv::FcuTakeoff;
  srv_takeoff_ = create_service<FcuTakeoff>(
    "/drone/internal/fcu/takeoff",
    [this](const std::shared_ptr<FcuTakeoff::Request> req,
           std::shared_ptr<FcuTakeoff::Response> res) { on_takeoff_request(req, res); });

  using FcuLand = drone_interfaces::srv::FcuLand;
  srv_land_ = create_service<FcuLand>(
    "/drone/internal/fcu/land",
    [this](const std::shared_ptr<FcuLand::Request> req,
           std::shared_ptr<FcuLand::Response> res) { on_land_request(req, res); });

  // Timer to clean up timed-out ACK entries
  ack_timeout_timer_ = create_wall_timer(
    std::chrono::milliseconds(500),
    [this]() { ack_tracker_->check_timeouts(); });

  RCLCPP_INFO(get_logger(),
    "Internal control services: arm, set_mode, rtl ready on /drone/internal/fcu/");
}

void Px4GatewayNode::on_arm_request(
  const std::shared_ptr<drone_interfaces::srv::FcuArm::Request> request,
  std::shared_ptr<drone_interfaces::srv::FcuArm::Response> response)
{
  RCLCPP_INFO(get_logger(), "FcuArm request: arm=%d force=%d",
    request->arm, request->force);
  // Send command and return immediately — telemetry confirmation happens
  // in drone_control, not here (avoids blocking the executor).
  (void)command_sender_->send_arm(request->arm, request->force);
  response->success = true;
  response->reason = "Arm command sent";
}

void Px4GatewayNode::on_set_mode_request(
  const std::shared_ptr<drone_interfaces::srv::FcuSetMode::Request> request,
  std::shared_ptr<drone_interfaces::srv::FcuSetMode::Response> response)
{
  uint8_t nav_state;
  if (!semantic_mode_to_nav_state(request->mode, nav_state)) {
    response->success = false;
    response->reason = "Unknown mode: " + request->mode;
    return;
  }

  RCLCPP_INFO(get_logger(), "FcuSetMode request: %s -> PX4 main_mode=%u",
    request->mode.c_str(), nav_state);

  if (request->mode == "EXTERNAL_CONTROL") {
    offboard_session_->start_presend();
    response->success = true;
    response->reason = "Offboard pre-send started";
    return;
  }
  if (request->mode == "HOLD" && offboard_session_->state() != OffboardSession::State::IDLE) {
    offboard_session_->exit_offboard();
    response->success = true;
    response->reason = "Offboard braking started";
    return;
  }
  (void)command_sender_->send_set_mode(nav_state, request->mode == "HOLD" ? 3 : 0);
  response->success = true;
  response->reason = "Mode command sent";
}

void Px4GatewayNode::on_rtl_request(
  const std::shared_ptr<drone_interfaces::srv::FcuReturnToLaunch::Request> /*request*/,
  std::shared_ptr<drone_interfaces::srv::FcuReturnToLaunch::Response> response)
{
  RCLCPP_INFO(get_logger(), "FcuReturnToLaunch request");
  (void)command_sender_->send_rtl();
  response->accepted = true;
  response->reason = "RTL command sent";
}

// ── Combined publication helpers ──

void Px4GatewayNode::try_publish_imu()
{
  // Need both sensor_combined and vehicle_attitude
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_sensor_combined_ || !has_vehicle_attitude_) {
    return;
  }
  // Publish IMU combining sensor data with attitude
  auto imu = telemetry_converter_->convert_imu(
    latest_sensor_combined_, latest_vehicle_attitude_);
  pub_imu_->publish(std::move(imu));
}

void Px4GatewayNode::try_publish_odometry()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_vehicle_local_position_ || !has_vehicle_attitude_) {
    return;
  }
  auto odom = telemetry_converter_->convert_local_odometry(
    latest_vehicle_local_position_, latest_vehicle_attitude_);
  pub_local_odometry_->publish(std::move(odom));
}

// ── Periodic VehicleState publication ──

void Px4GatewayNode::publish_vehicle_state()
{
  total_messages_.store(transport_->message_count(), std::memory_order_relaxed);

  drone_interfaces::msg::VehicleState state;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (has_vehicle_status_ && has_vehicle_land_detected_) {
      const bool gps_valid = has_sensor_gps_ && (latest_sensor_gps_.fix_type >= 2);
      const bool pos_valid = has_vehicle_local_position_ &&
                             latest_vehicle_local_position_.xy_valid &&
                             latest_vehicle_local_position_.z_valid;
      const bool vel_valid = has_vehicle_local_position_ &&
                             latest_vehicle_local_position_.v_xy_valid &&
                             latest_vehicle_local_position_.v_z_valid;

      state = telemetry_converter_->convert_vehicle_status(
        latest_vehicle_status_, latest_vehicle_land_detected_,
        gps_valid, pos_valid, vel_valid);
    } else {
      // No data yet — publish minimal state
      state.header.stamp = now();
      state.header.frame_id = "";
      state.landed_state = drone_interfaces::msg::VehicleState::LANDED_UNKNOWN;
    }
  }

  // Set connection status (outside lock — connection monitor is thread-safe)
  connection_monitor_->populate_vehicle_state(state);

  pub_vehicle_state_->publish(std::move(state));
}

// ── Phase 5: Velocity setpoint subscriber ──

void Px4GatewayNode::setup_velocity_subscriber()
{
  sub_velocity_setpoint_ = create_subscription<drone_interfaces::msg::VelocityCommand>(
    "/drone/internal/fcu/velocity_setpoint",
    rclcpp::QoS(1).best_effort(),
    [this](drone_interfaces::msg::VelocityCommand::ConstSharedPtr msg) {
      offboard_session_->update_setpoint(
        static_cast<float>(msg->twist.linear.x),
        static_cast<float>(msg->twist.linear.y),
        static_cast<float>(msg->twist.linear.z),
        static_cast<float>(msg->twist.angular.z));
      if (offboard_session_->state() == OffboardSession::State::IDLE) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Velocity setpoint received but Offboard session is IDLE — ignoring");
      }
    });

  RCLCPP_INFO(get_logger(), "Velocity setpoint subscriber ready on /drone/internal/fcu/velocity_setpoint");

  // Warm up the ACK path: send a no-op so PX4 creates the ACK DDS writer.
  RCLCPP_INFO(get_logger(), "Warming up ACK path...");
  auto warmup_cmd = px4_msgs::msg::VehicleCommand{};
  warmup_cmd.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_REQUEST_MESSAGE;
  warmup_cmd.target_system = 1; warmup_cmd.target_component = 1;
  warmup_cmd.source_system = 255; warmup_cmd.from_external = true;
  command_sender_->send_vehicle_command(warmup_cmd);
}

void Px4GatewayNode::on_takeoff_request(
  const std::shared_ptr<drone_interfaces::srv::FcuTakeoff::Request> request,
  std::shared_ptr<drone_interfaces::srv::FcuTakeoff::Response> response)
{
  RCLCPP_INFO(get_logger(), "FcuTakeoff request: altitude=%.1f", request->target_altitude);
  float altitude_amsl = request->target_altitude;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_vehicle_global_position_) {
      response->accepted = false;
      response->reason = "Global position unavailable for takeoff altitude";
      return;
    }
    altitude_amsl += latest_vehicle_global_position_.alt;
  }
  (void)command_sender_->send_takeoff(altitude_amsl);
  response->accepted = true;
  response->reason = "Takeoff command sent";
}

void Px4GatewayNode::on_land_request(
  const std::shared_ptr<drone_interfaces::srv::FcuLand::Request> /*request*/,
  std::shared_ptr<drone_interfaces::srv::FcuLand::Response> response)
{
  RCLCPP_INFO(get_logger(), "FcuLand request");
  (void)command_sender_->send_land();
  response->accepted = true;
  response->reason = "Land command sent";
}

}  // namespace drone::px4_gateway
