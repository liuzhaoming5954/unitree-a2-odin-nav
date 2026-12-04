#include "a2_cmd_vel_bridge/chassis_sdk.hpp"

#include <rclcpp/rclcpp.hpp>

namespace a2_cmd_vel_bridge
{

namespace
{

class SimChassisSdk final : public ChassisSdk
{
public:
  explicit SimChassisSdk(rclcpp::Logger logger) : logger_(std::move(logger)) {}

  bool init(const std::string& network_interface, StateCallback state_cb) override
  {
    state_cb_ = std::move(state_cb);
    RCLCPP_INFO(logger_, "[SIM] Initialized simulated Unitree A2 SDK (nic=%s)",
                network_interface.c_str());
    return true;
  }

  void shutdown() override
  {
    RCLCPP_INFO(logger_, "[SIM] Simulated Unitree A2 SDK shut down");
  }

  int32_t standUp() override
  {
    RCLCPP_INFO(logger_, "[SIM] StandUp()");
    return 0;
  }

  int32_t balanceStand() override
  {
    RCLCPP_INFO(logger_, "[SIM] BalanceStand()");
    return 0;
  }

  int32_t move(float vx, float vy, float vyaw) override
  {
    RCLCPP_DEBUG(logger_, "[SIM] Move(vx=%.3f, vy=%.3f, vyaw=%.3f)", vx, vy, vyaw);
    return 0;
  }

  int32_t stopMove() override
  {
    RCLCPP_DEBUG(logger_, "[SIM] StopMove()");
    return 0;
  }

  int32_t switchGait(int gait_id) override
  {
    RCLCPP_INFO(logger_, "[SIM] SwitchGait(%d)", gait_id);
    return 0;
  }

private:
  rclcpp::Logger logger_;
  StateCallback state_cb_;
};

}  // namespace

std::shared_ptr<ChassisSdk> makeSimChassisSdk(rclcpp::Logger logger)
{
  return std::make_shared<SimChassisSdk>(std::move(logger));
}

}  // namespace a2_cmd_vel_bridge
