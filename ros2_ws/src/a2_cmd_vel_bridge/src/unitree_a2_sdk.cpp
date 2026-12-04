#include "a2_cmd_vel_bridge/chassis_sdk.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <rclcpp/rclcpp.hpp>

#ifndef A2_SIMULATION_MODE
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/a2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#endif

namespace a2_cmd_vel_bridge
{

#ifndef A2_SIMULATION_MODE
namespace
{

/** @brief Resolve the PC3 NIC/bridge connected to Unitree PC1 (192.168.123.0/24). */
std::string resolveUnitreeInterface(const std::string& requested)
{
  if (!requested.empty() && requested != "auto")
  {
    return requested;
  }

  std::string matched;
  struct ifaddrs* ifs = nullptr;
  if (getifaddrs(&ifs) == 0)
  {
    for (struct ifaddrs* p = ifs; p != nullptr; p = p->ifa_next)
    {
      if (p->ifa_addr == nullptr || p->ifa_addr->sa_family != AF_INET)
      {
        continue;
      }
      const auto* sin = reinterpret_cast<const struct sockaddr_in*>(p->ifa_addr);
      const uint32_t ip = ntohl(sin->sin_addr.s_addr);
      if ((ip & 0xFFFFFF00u) == 0xC0A87B00u)  // 192.168.123.0/24
      {
        matched = p->ifa_name;
        break;
      }
    }
    freeifaddrs(ifs);
  }
  return matched;
}

class UnitreeA2Sdk final : public ChassisSdk
{
public:
  explicit UnitreeA2Sdk(rclcpp::Logger logger) : logger_(std::move(logger)) {}

  bool init(const std::string& network_interface, StateCallback state_cb) override
  {
    const std::string iface = resolveUnitreeInterface(network_interface);
    if (iface.empty())
    {
      RCLCPP_ERROR(logger_,
                   "Cannot locate a 192.168.123.0/24 interface (requested='%s'). "
                   "Set bridge.native.network_interface explicitly or check PC3 networking.",
                   network_interface.c_str());
      return false;
    }

    RCLCPP_INFO(logger_, "Initializing unitree_sdk2 Domain 0 on interface '%s'", iface.c_str());
    unitree::robot::ChannelFactory::Instance()->Init(0, iface);

    sport_client_ = std::make_unique<unitree::robot::a2::SportClient>();
    sport_client_->SetTimeout(5.0f);
    sport_client_->Init();

    state_cb_ = std::move(state_cb);
    if (state_cb_)
    {
      state_sub_ = std::make_unique<
          unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>>(
          "rt/lf/sportmodestate");
      state_sub_->InitChannel(
          [this](const void* msg) { onSportModeState(msg); }, 1);
    }
    return true;
  }

  void shutdown() override
  {
    state_sub_.reset();
    sport_client_.reset();
  }

  int32_t standUp() override
  {
    return sport_client_ ? sport_client_->StandUp() : -1;
  }

  int32_t balanceStand() override
  {
    return sport_client_ ? sport_client_->BalanceStand() : -1;
  }

  int32_t move(float vx, float vy, float vyaw) override
  {
    return sport_client_ ? sport_client_->Move(vx, vy, vyaw) : -1;
  }

  int32_t stopMove() override
  {
    return sport_client_ ? sport_client_->StopMove() : -1;
  }

  int32_t switchGait(int gait_id) override
  {
    return sport_client_ ? sport_client_->SwitchGait(gait_id) : -1;
  }

private:
  void onSportModeState(const void* msg)
  {
    if (msg == nullptr || !state_cb_)
    {
      return;
    }
    const auto* raw = static_cast<const unitree_go::msg::dds_::SportModeState_*>(msg);
    SportStateSnapshot out;
    out.error_code = raw->error_code();
    out.mode = raw->mode();
    out.gait_type = raw->gait_type();
    out.velocity = {raw->velocity()[0], raw->velocity()[1], raw->velocity()[2]};
    out.yaw_speed = raw->yaw_speed();
    for (size_t i = 0; i < 4; ++i)
    {
      out.foot_force[i] = static_cast<float>(raw->foot_force()[i]);
      out.range_obstacle[i] = raw->range_obstacle()[i];
      out.foot_z[i] = raw->foot_position_body()[i * 3 + 2];
    }
    state_cb_(out);
  }

  rclcpp::Logger logger_;
  StateCallback state_cb_;
  std::unique_ptr<unitree::robot::a2::SportClient> sport_client_;
  std::unique_ptr<
      unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>>
      state_sub_;
};

}  // namespace
#endif  // A2_SIMULATION_MODE

std::shared_ptr<ChassisSdk> makeUnitreeA2Sdk(rclcpp::Logger logger)
{
#ifdef A2_SIMULATION_MODE
  RCLCPP_INFO(logger, "Compiled with SIMULATION_MODE=ON; using SimChassisSdk");
  return makeSimChassisSdk(std::move(logger));
#else
  return std::make_shared<UnitreeA2Sdk>(std::move(logger));
#endif
}

}  // namespace a2_cmd_vel_bridge
