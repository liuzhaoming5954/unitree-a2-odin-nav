#include "a2_cmd_vel_bridge/a2_bridge.hpp"

#include <csignal>
#include <thread>

namespace
{
a2_cmd_vel_bridge::A2Bridge* g_bridge = nullptr;

void signalHandler(int /*sig*/)
{
  if (g_bridge != nullptr)
  {
    g_bridge->requestStop();
  }
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::uninstall_signal_handlers();

  auto node = std::make_shared<rclcpp::Node>("a2_cmd_vel_bridge");
  a2_cmd_vel_bridge::A2Bridge bridge(
      node,
      nullptr,
      [] { return std::chrono::steady_clock::now(); },
      [](bool sim_mode, rclcpp::Logger logger) {
        return sim_mode ? a2_cmd_vel_bridge::makeSimChassisSdk(std::move(logger))
                        : a2_cmd_vel_bridge::makeUnitreeA2Sdk(std::move(logger));
      });
  g_bridge = &bridge;
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);

  if (!bridge.init())
  {
    RCLCPP_ERROR(node->get_logger(), "a2_cmd_vel_bridge initialization failed");
    g_bridge = nullptr;
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  bridge.spin();
  bridge.shutdown();

  executor.cancel();
  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  g_bridge = nullptr;
  rclcpp::shutdown();
  return 0;
}
