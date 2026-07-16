#include "drone_control/fcu_command_client.hpp"
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <future>

namespace drone::control
{

FcuCommandClient::FcuCommandClient(rclcpp::Node & node)
{
  // Create clients on the main node
  arm_client_ = node.create_client<drone_interfaces::srv::FcuArm>(
    "/drone/internal/fcu/arm");
  mode_client_ = node.create_client<drone_interfaces::srv::FcuSetMode>(
    "/drone/internal/fcu/set_mode");
  rtl_client_ = node.create_client<drone_interfaces::srv::FcuReturnToLaunch>(
    "/drone/internal/fcu/rtl");
  takeoff_client_ = node.create_client<drone_interfaces::srv::FcuTakeoff>(
    "/drone/internal/fcu/takeoff");
  land_client_ = node.create_client<drone_interfaces::srv::FcuLand>(
    "/drone/internal/fcu/land");
}

// Run an async service call on a background thread with its own executor,
// so it doesn't deadlock with the main node's executor.
template<typename ClientT, typename RequestT>
static auto call_service_on_thread(
  rclcpp::Node::SharedPtr node,
  typename ClientT::SharedPtr client,
  typename RequestT::SharedPtr request,
  std::chrono::seconds timeout)
{
  return std::async(std::launch::async, [node, client, request, timeout]() {
    // Run a single-threaded executor on this thread just for the response
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
    auto future = client->async_send_request(request);
    auto ret = executor->spin_until_future_complete(future, timeout);
    executor->remove_node(node);
    if (ret == rclcpp::FutureReturnCode::SUCCESS) {
      return std::make_pair(true, std::optional(future.get()));
    }
    return std::make_pair(false, std::optional<decltype(future.get())>());
  });
}

std::pair<bool, std::string> FcuCommandClient::arm(
  bool arm, bool force, std::chrono::seconds timeout)
{
  if (!arm_client_->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuArm service not available"};
  }
  auto req = std::make_shared<drone_interfaces::srv::FcuArm::Request>();
  req->arm = arm;
  req->force = force;
  // Use a separate node+executor for the call to avoid deadlock
  auto tmp_node = std::make_shared<rclcpp::Node>("_fcu_arm_client");
  auto tmp_client = tmp_node->create_client<drone_interfaces::srv::FcuArm>(
    "/drone/internal/fcu/arm");
  if (!tmp_client->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuArm service not available"};
  }
  auto future = tmp_client->async_send_request(req);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(tmp_node);
  auto ret = executor->spin_until_future_complete(future, timeout);
  executor->remove_node(tmp_node);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    return {false, "FcuArm timeout"};
  }
  auto resp = future.get();
  return {resp->success, resp->reason};
}

std::pair<bool, std::string> FcuCommandClient::set_mode(
  const std::string & mode, std::chrono::seconds timeout)
{
  if (!mode_client_->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuSetMode service not available"};
  }
  auto req = std::make_shared<drone_interfaces::srv::FcuSetMode::Request>();
  req->mode = mode;
  auto tmp_node = std::make_shared<rclcpp::Node>("_fcu_mode_client");
  auto tmp_client = tmp_node->create_client<drone_interfaces::srv::FcuSetMode>(
    "/drone/internal/fcu/set_mode");
  if (!tmp_client->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuSetMode service not available"};
  }
  auto future = tmp_client->async_send_request(req);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(tmp_node);
  auto ret = executor->spin_until_future_complete(future, timeout);
  executor->remove_node(tmp_node);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    return {false, "FcuSetMode timeout"};
  }
  auto resp = future.get();
  return {resp->success, resp->reason};
}

std::pair<bool, std::string> FcuCommandClient::rtl(std::chrono::seconds timeout)
{
  if (!rtl_client_->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuRtl service not available"};
  }
  auto req = std::make_shared<drone_interfaces::srv::FcuReturnToLaunch::Request>();
  auto tmp_node = std::make_shared<rclcpp::Node>("_fcu_rtl_client");
  auto tmp_client = tmp_node->create_client<drone_interfaces::srv::FcuReturnToLaunch>(
    "/drone/internal/fcu/rtl");
  if (!tmp_client->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuRtl service not available"};
  }
  auto future = tmp_client->async_send_request(req);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(tmp_node);
  auto ret = executor->spin_until_future_complete(future, timeout);
  executor->remove_node(tmp_node);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    return {false, "FcuRtl timeout"};
  }
  auto resp = future.get();
  return {resp->accepted, resp->reason};
}

std::pair<bool, std::string> FcuCommandClient::takeoff(
  float altitude, std::chrono::seconds timeout)
{
  if (!takeoff_client_->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuTakeoff service not available"};
  }
  auto req = std::make_shared<drone_interfaces::srv::FcuTakeoff::Request>();
  req->target_altitude = altitude;
  auto tmp_node = std::make_shared<rclcpp::Node>("_fcu_takeoff_client");
  auto tmp_client = tmp_node->create_client<drone_interfaces::srv::FcuTakeoff>(
    "/drone/internal/fcu/takeoff");
  if (!tmp_client->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuTakeoff service not available"};
  }
  auto future = tmp_client->async_send_request(req);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(tmp_node);
  auto ret = executor->spin_until_future_complete(future, timeout);
  executor->remove_node(tmp_node);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    return {false, "FcuTakeoff timeout"};
  }
  auto resp = future.get();
  return {resp->accepted, resp->reason};
}

std::pair<bool, std::string> FcuCommandClient::land(std::chrono::seconds timeout)
{
  if (!land_client_->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuLand service not available"};
  }
  auto req = std::make_shared<drone_interfaces::srv::FcuLand::Request>();
  auto tmp_node = std::make_shared<rclcpp::Node>("_fcu_land_client");
  auto tmp_client = tmp_node->create_client<drone_interfaces::srv::FcuLand>(
    "/drone/internal/fcu/land");
  if (!tmp_client->wait_for_service(std::chrono::seconds(2))) {
    return {false, "FcuLand service not available"};
  }
  auto future = tmp_client->async_send_request(req);
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(tmp_node);
  auto ret = executor->spin_until_future_complete(future, timeout);
  executor->remove_node(tmp_node);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    return {false, "FcuLand timeout"};
  }
  auto resp = future.get();
  return {resp->accepted, resp->reason};
}

}  // namespace drone::control
