#ifndef A2_CMD_VEL_BRIDGE_A2_BRIDGE_HPP
#define A2_CMD_VEL_BRIDGE_A2_BRIDGE_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "a2_cmd_vel_bridge/chassis_sdk.hpp"

namespace a2_cmd_vel_bridge
{

/** @brief Bridge state machine values published to /a2/bridge_status. */
enum class BridgeState
{
  IDLE,
  MOVING,
  WATCHDOG_TIMEOUT,
  ESTOP
};

/** @brief Configurable node parameters aligned with robots/a2/robot.yaml. */
struct BridgeParams
{
  std::string cmd_vel_topic = "/cmd_vel";
  double max_linear_vel = 0.60;    // Forward vx upper limit [m/s]
  double min_vx = -0.30;           // Backward vx lower limit [m/s]
  double max_vy = 0.30;            // Lateral vy symmetric limit [m/s]
  double max_angular_vel = 0.50;   // Yaw rate symmetric limit [rad/s]
  double cmd_vel_timeout = 0.40;   // Watchdog timeout [s]
  double control_rate = 50.0;      // Dispatch loop rate [Hz]
  double deadzone = 0.02;          // Zero-clamp deadband for vx, vy, vyaw
  std::string network_interface = "auto";
  bool stand_on_start = false;     // Safety default: never StandUp automatically
  bool simulation_mode = false;    // Runtime override to use SimChassisSdk
  bool publish_state = true;       // Republish rt/lf/sportmodestate diagnostics
  int climb_gait_id = 5;           // ID_CLIMB_MODE in A2 SportClient
  int default_gait_id = 3;         // ID_DEFAULT_MODE in A2 SportClient
};

using SteadyClockFn = std::function<std::chrono::steady_clock::time_point()>;

/** @brief ROS 2 Twist -> Unitree A2 SportClient bridge with clamping, deadzone, watchdog, and E-Stop. */
class A2Bridge
{
public:
  A2Bridge(const rclcpp::Node::SharedPtr& node,
           std::shared_ptr<ChassisSdk> sdk,
           SteadyClockFn now_fn = [] { return std::chrono::steady_clock::now(); },
           SdkFactoryFn sdk_factory = {});
  ~A2Bridge();

  A2Bridge(const A2Bridge&) = delete;
  A2Bridge& operator=(const A2Bridge&) = delete;

  bool init();
  void step();
  void spin();
  void requestStop();
  void shutdown();

  const BridgeParams& params() const { return params_; }
  BridgeState state() const { return state_.load(); }
  bool estopActive() const { return estop_active_.load(); }

  static const char* stateToString(BridgeState state);
  static double clampRange(double value, double min_val, double max_val);
  static double applyDeadzone(double value, double deadzone);

private:
  void loadParams();
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void estopCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void setClimbModeCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                            std::shared_ptr<std_srvs::srv::SetBool::Response> res);
  void sportStateCallback(const SportStateSnapshot& snapshot);
  void transitionState(BridgeState next_state);
  void publishStatus(BridgeState state);
  int32_t safeStopMove();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ChassisSdk> sdk_;
  SteadyClockFn now_fn_;
  SdkFactoryFn sdk_factory_;
  BridgeParams params_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr climb_srv_;

  std::mutex cmd_mutex_;
  double latest_vx_ = 0.0;
  double latest_vy_ = 0.0;
  double latest_vyaw_ = 0.0;
  bool has_cmd_ = false;
  std::chrono::steady_clock::time_point last_cmd_time_;

  std::mutex sdk_mutex_;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> shutdown_done_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> estop_active_{false};
  std::atomic<BridgeState> state_{BridgeState::IDLE};
  bool last_sent_nonzero_{false};
};

}  // namespace a2_cmd_vel_bridge

#endif  // A2_CMD_VEL_BRIDGE_A2_BRIDGE_HPP
