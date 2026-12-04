#include "a2_cmd_vel_bridge/a2_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

namespace a2_cmd_vel_bridge
{

namespace
{
constexpr double kHardMaxLinear = 1.5;
constexpr double kHardMaxAngular = 1.5;
}  // namespace

A2Bridge::A2Bridge(const rclcpp::Node::SharedPtr& node,
                   std::shared_ptr<ChassisSdk> sdk,
                   SteadyClockFn now_fn,
                   SdkFactoryFn sdk_factory)
  : node_(node),
    sdk_(std::move(sdk)),
    now_fn_(std::move(now_fn)),
    sdk_factory_(std::move(sdk_factory))
{
}

A2Bridge::~A2Bridge()
{
  shutdown();
}

const char* A2Bridge::stateToString(BridgeState state)
{
  switch (state)
  {
    case BridgeState::IDLE:             return "IDLE";
    case BridgeState::MOVING:           return "MOVING";
    case BridgeState::WATCHDOG_TIMEOUT: return "WATCHDOG_TIMEOUT";
    case BridgeState::ESTOP:            return "ESTOP";
  }
  return "IDLE";
}

double A2Bridge::clampRange(double value, double min_val, double max_val)
{
  if (!std::isfinite(value))
  {
    return 0.0;
  }
  if (min_val > max_val)
  {
    return 0.0;
  }
  return std::max(min_val, std::min(max_val, value));
}

double A2Bridge::applyDeadzone(double value, double deadzone)
{
  if (!std::isfinite(value))
  {
    return 0.0;
  }
  return std::fabs(value) < std::fabs(deadzone) ? 0.0 : value;
}

void A2Bridge::loadParams()
{
  params_.cmd_vel_topic = node_->declare_parameter("cmd_vel_topic", params_.cmd_vel_topic);
  params_.max_linear_vel = node_->declare_parameter("max_linear_vel", params_.max_linear_vel);
  params_.min_vx = node_->declare_parameter("min_vx", params_.min_vx);
  params_.max_vy = node_->declare_parameter("max_vy", params_.max_vy);
  params_.max_angular_vel = node_->declare_parameter("max_angular_vel", params_.max_angular_vel);
  params_.cmd_vel_timeout = node_->declare_parameter("cmd_vel_timeout", params_.cmd_vel_timeout);
  params_.control_rate = node_->declare_parameter("control_rate", params_.control_rate);
  params_.deadzone = node_->declare_parameter("deadzone", params_.deadzone);
  params_.network_interface =
      node_->declare_parameter("network_interface", params_.network_interface);
  params_.stand_on_start = node_->declare_parameter("stand_on_start", params_.stand_on_start);
  params_.simulation_mode = node_->declare_parameter("simulation_mode", params_.simulation_mode);
  params_.publish_state = node_->declare_parameter("publish_state", params_.publish_state);
  params_.climb_gait_id = node_->declare_parameter("climb_gait_id", params_.climb_gait_id);
  params_.default_gait_id = node_->declare_parameter("default_gait_id", params_.default_gait_id);

  params_.max_linear_vel = clampRange(params_.max_linear_vel, 0.05, kHardMaxLinear);
  params_.min_vx = clampRange(params_.min_vx, -kHardMaxLinear, 0.0);
  params_.max_vy = clampRange(params_.max_vy, 0.0, kHardMaxLinear);
  params_.max_angular_vel = clampRange(params_.max_angular_vel, 0.05, kHardMaxAngular);
  if (!std::isfinite(params_.cmd_vel_timeout) || params_.cmd_vel_timeout <= 0.0)
  {
    params_.cmd_vel_timeout = 0.40;
  }
  if (!std::isfinite(params_.control_rate) || params_.control_rate < 10.0 ||
      params_.control_rate > 200.0)
  {
    params_.control_rate = 50.0;
  }
  if (!std::isfinite(params_.deadzone) || params_.deadzone < 0.0)
  {
    params_.deadzone = 0.02;
  }

  RCLCPP_INFO(node_->get_logger(),
              "a2_cmd_vel_bridge config: topic=%s vx=[%.2f, %.2f] vy=+-%.2f vyaw=+-%.2f "
              "deadzone=%.3f timeout=%.2fs rate=%.1fHz nic=%s stand_on_start=%s sim=%s",
              params_.cmd_vel_topic.c_str(), params_.min_vx, params_.max_linear_vel,
              params_.max_vy, params_.max_angular_vel, params_.deadzone,
              params_.cmd_vel_timeout, params_.control_rate, params_.network_interface.c_str(),
              params_.stand_on_start ? "true" : "false",
              params_.simulation_mode ? "true" : "false");
}

bool A2Bridge::init()
{
  loadParams();

  if (!sdk_)
  {
    sdk_ = sdk_factory_ ? sdk_factory_(params_.simulation_mode, node_->get_logger())
                        : makeSimChassisSdk(node_->get_logger());
  }
  if (!sdk_)
  {
    RCLCPP_ERROR(node_->get_logger(), "ChassisSdk instance is null");
    return false;
  }

  status_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/a2/bridge_status", rclcpp::QoS(1).transient_local());
  if (params_.publish_state)
  {
    state_pub_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>(
        "/a2/sport_mode_state", 10);
  }

  ChassisSdk::StateCallback state_cb;
  if (params_.publish_state)
  {
    state_cb = [this](const SportStateSnapshot& snapshot) { sportStateCallback(snapshot); };
  }

  if (!sdk_->init(params_.network_interface, state_cb))
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to initialize Unitree A2 SDK on interface '%s'",
                 params_.network_interface.c_str());
    return false;
  }

  if (params_.stand_on_start)
  {
    RCLCPP_WARN(node_->get_logger(),
                "stand_on_start=true: commanding StandUp() + BalanceStand()");
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    sdk_->standUp();
    sdk_->balanceStand();
  }

  cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      params_.cmd_vel_topic, 10,
      std::bind(&A2Bridge::cmdVelCallback, this, std::placeholders::_1));
  estop_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/a2/estop", 10,
      std::bind(&A2Bridge::estopCallback, this, std::placeholders::_1));
  climb_srv_ = node_->create_service<std_srvs::srv::SetBool>(
      "/a2/set_climb_mode",
      std::bind(&A2Bridge::setClimbModeCallback, this, std::placeholders::_1,
                std::placeholders::_2));

  initialized_.store(true);
  publishStatus(BridgeState::IDLE);
  return true;
}

void A2Bridge::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_mutex_);
  latest_vx_ = msg->linear.x;
  latest_vy_ = msg->linear.y;
  latest_vyaw_ = msg->angular.z;
  has_cmd_ = true;
  last_cmd_time_ = now_fn_();
}

void A2Bridge::estopCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  const bool engage = msg->data;
  if (engage)
  {
    const bool already = estop_active_.exchange(true);
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      latest_vx_ = 0.0;
      latest_vy_ = 0.0;
      latest_vyaw_ = 0.0;
      has_cmd_ = false;
    }
    safeStopMove();
    transitionState(BridgeState::ESTOP);
    if (!already)
    {
      RCLCPP_WARN(node_->get_logger(), "/a2/estop engaged: StopMove() executed");
    }
    return;
  }

  if (estop_active_.exchange(false))
  {
    // Require a fresh /cmd_vel after E-Stop release instead of replaying old commands.
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    latest_vx_ = 0.0;
    latest_vy_ = 0.0;
    latest_vyaw_ = 0.0;
    has_cmd_ = false;
    RCLCPP_INFO(node_->get_logger(), "/a2/estop released: returning to IDLE");
    transitionState(BridgeState::IDLE);
  }
}

void A2Bridge::setClimbModeCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  if (!initialized_.load() || shutdown_done_.load())
  {
    res->success = false;
    res->message = "Bridge is not initialized";
    return;
  }

  const int target_gait = req->data ? params_.climb_gait_id : params_.default_gait_id;
  int32_t ret = -1;
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    ret = sdk_->switchGait(target_gait);
  }
  res->success = (ret == 0);
  res->message = std::string("SwitchGait(") + std::to_string(target_gait) +
                 (res->success ? ") succeeded" : ") failed with code " + std::to_string(ret));
  if (!res->success)
  {
    RCLCPP_WARN(node_->get_logger(), "%s", res->message.c_str());
  }
}

void A2Bridge::sportStateCallback(const SportStateSnapshot& s)
{
  if (!state_pub_ || shutdown_done_.load())
  {
    return;
  }
  std_msgs::msg::Float32MultiArray out;
  out.data.reserve(19);
  out.data.push_back(static_cast<float>(s.error_code));
  out.data.push_back(static_cast<float>(s.mode));
  out.data.push_back(static_cast<float>(s.gait_type));
  out.data.push_back(s.velocity[0]);
  out.data.push_back(s.velocity[1]);
  out.data.push_back(s.velocity[2]);
  out.data.push_back(s.yaw_speed);
  for (float f : s.foot_force) out.data.push_back(f);
  for (float r : s.range_obstacle) out.data.push_back(r);
  for (float z : s.foot_z) out.data.push_back(z);
  state_pub_->publish(out);
}

void A2Bridge::publishStatus(BridgeState state)
{
  if (!status_pub_)
  {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = stateToString(state);
  status_pub_->publish(msg);
}

void A2Bridge::transitionState(BridgeState next_state)
{
  const BridgeState prev = state_.exchange(next_state);
  if (prev != next_state)
  {
    publishStatus(next_state);
  }
}

int32_t A2Bridge::safeStopMove()
{
  if (!sdk_)
  {
    return -1;
  }
  std::lock_guard<std::mutex> lock(sdk_mutex_);
  last_sent_nonzero_ = false;
  return sdk_->stopMove();
}

void A2Bridge::step()
{
  if (!initialized_.load() || shutdown_done_.load() || stop_requested_.load())
  {
    return;
  }

  if (estop_active_.load())
  {
    transitionState(BridgeState::ESTOP);
    return;
  }

  double raw_vx = 0.0;
  double raw_vy = 0.0;
  double raw_vyaw = 0.0;
  bool has_cmd = false;
  std::chrono::steady_clock::time_point last_cmd_time;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    raw_vx = latest_vx_;
    raw_vy = latest_vy_;
    raw_vyaw = latest_vyaw_;
    has_cmd = has_cmd_;
    last_cmd_time = last_cmd_time_;
  }

  if (!has_cmd)
  {
    transitionState(BridgeState::IDLE);
    return;
  }

  const double elapsed_sec =
      std::chrono::duration<double>(now_fn_() - last_cmd_time).count();
  if (elapsed_sec > params_.cmd_vel_timeout)
  {
    if (state_.load() != BridgeState::WATCHDOG_TIMEOUT)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "/cmd_vel watchdog timeout (%.3fs > %.3fs): calling StopMove()",
                  elapsed_sec, params_.cmd_vel_timeout);
      safeStopMove();
      transitionState(BridgeState::WATCHDOG_TIMEOUT);
    }
    return;
  }

  const double vx = applyDeadzone(
      clampRange(raw_vx, params_.min_vx, params_.max_linear_vel), params_.deadzone);
  const double vy = applyDeadzone(
      clampRange(raw_vy, -params_.max_vy, params_.max_vy), params_.deadzone);
  const double vyaw = applyDeadzone(
      clampRange(raw_vyaw, -params_.max_angular_vel, params_.max_angular_vel),
      params_.deadzone);

  const bool is_zero = (vx == 0.0 && vy == 0.0 && vyaw == 0.0);
  if (is_zero)
  {
    if (last_sent_nonzero_ || state_.load() == BridgeState::MOVING)
    {
      safeStopMove();
    }
    transitionState(BridgeState::IDLE);
    return;
  }

  int32_t ret = 0;
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    ret = sdk_->move(static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
    last_sent_nonzero_ = true;
  }
  if (ret != 0)
  {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "SportClient::Move failed: ret=%d cmd=(%.3f, %.3f, %.3f)",
                         ret, vx, vy, vyaw);
  }
  transitionState(BridgeState::MOVING);
}

void A2Bridge::spin()
{
  const auto period = std::chrono::duration<double>(1.0 / params_.control_rate);
  auto next_tick = std::chrono::steady_clock::now();

  while (rclcpp::ok() && !stop_requested_.load())
  {
    step();
    next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    const auto now = std::chrono::steady_clock::now();
    if (next_tick > now)
    {
      std::this_thread::sleep_until(next_tick);
    }
    else
    {
      next_tick = now;
    }
  }
}

void A2Bridge::requestStop()
{
  stop_requested_.store(true);
}

void A2Bridge::shutdown()
{
  if (shutdown_done_.exchange(true))
  {
    return;
  }
  if (initialized_.load())
  {
    safeStopMove();
    sdk_->shutdown();
  }
}

}  // namespace a2_cmd_vel_bridge
