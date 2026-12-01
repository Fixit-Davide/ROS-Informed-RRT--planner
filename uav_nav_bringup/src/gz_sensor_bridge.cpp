// One-way Gazebo -> ROS bridge that shuts down cleanly.
//
// ros_gz_bridge's parameter_bridge lets rclcpp's signal handler close the ROS context while
// Gazebo's transport thread keeps delivering messages: the next publish throws and the
// process aborts (exit -6) in about half of the shutdowns. Tearing the bridge down in order
// (Gazebo subscriptions first) can hang in Gazebo transport instead, and a bridge left
// running keeps publishing an old simulation's /clock into the next one. This bridge only
// relays messages and holds no state: on SIGINT or SIGTERM it exits at once, status 0.
//
// usage: gz_sensor_bridge TOPIC@ROS_TYPE[GZ_TYPE ... [--ros-args ...]
// (the parameter_bridge syntax, Gazebo -> ROS only). Topics are remapped with --ros-args -r.

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <ros_gz_bridge/ros_gz_bridge.hpp>

namespace
{
std::atomic<bool> g_stop{false};

void onSignal(int) {g_stop = true;}

bool parse(const std::string & arg, ros_gz_bridge::BridgeConfig & config)
{
  const auto at = arg.find('@');
  const auto bracket = arg.find('[', at == std::string::npos ? 0 : at);
  if (at == std::string::npos || bracket == std::string::npos || at == 0 ||
    bracket <= at + 1 || bracket + 1 >= arg.size())
  {
    return false;
  }
  config.ros_topic_name = config.gz_topic_name = arg.substr(0, at);
  config.ros_type_name = arg.substr(at + 1, bracket - at - 1);
  config.gz_type_name = arg.substr(bracket + 1);
  config.direction = ros_gz_bridge::BridgeDirection::GZ_TO_ROS;
  return true;
}
}  // namespace

int main(int argc, char ** argv)
{
  // Our own handlers: SIGINT/SIGTERM only ask the loop below to stop.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  std::vector<ros_gz_bridge::BridgeConfig> configs;
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  for (size_t i = 1; i < args.size(); ++i) {
    ros_gz_bridge::BridgeConfig config;
    if (!parse(args[i], config)) {
      std::cerr << "gz_sensor_bridge: expected TOPIC@ROS_TYPE[GZ_TYPE, got '" << args[i] << "'\n";
      rclcpp::shutdown();
      return 1;
    }
    configs.push_back(config);
  }

  // Named by the launch file (__node:=...), like parameter_bridge.
  auto bridge = std::make_shared<ros_gz_bridge::RosGzBridge>();
  for (const auto & c : configs) {
    RCLCPP_INFO(
      bridge->get_logger(), "Bridging Gazebo %s (%s) -> ROS %s", c.gz_topic_name.c_str(),
      c.gz_type_name.c_str(), c.ros_type_name.c_str());
    bridge->add_bridge(c);
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  while (!g_stop && rclcpp::ok()) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  std::cout << "gz_sensor_bridge: stopping" << std::endl;
  std::_Exit(0);
}
