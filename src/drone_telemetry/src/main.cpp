#include <rclcpp/rclcpp.hpp>

#include "drone_telemetry/telemetry_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<drone::telemetry::TelemetryNode>(
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  node->initialize();

  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
