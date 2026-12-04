#ifndef A2_CMD_VEL_BRIDGE_CHASSIS_SDK_HPP
#define A2_CMD_VEL_BRIDGE_CHASSIS_SDK_HPP

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/logger.hpp>

namespace a2_cmd_vel_bridge
{

/** @brief Lightweight copy of A2 SportModeState fields decoupled from SDK headers. */
struct SportStateSnapshot
{
  uint32_t error_code = 0;
  uint8_t mode = 0;
  uint8_t gait_type = 0;
  std::array<float, 3> velocity{0.0f, 0.0f, 0.0f};
  float yaw_speed = 0.0f;
  std::array<float, 4> foot_force{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, 4> range_obstacle{0.0f, 0.0f, 0.0f, 0.0f};
  std::array<float, 4> foot_z{0.0f, 0.0f, 0.0f, 0.0f};
};

/** @brief Abstract seam over Unitree A2 SDK calls so bridge logic can be tested without hardware. */
class ChassisSdk
{
public:
  using StateCallback = std::function<void(const SportStateSnapshot&)>;

  virtual ~ChassisSdk() = default;

  virtual bool init(const std::string& network_interface, StateCallback state_cb) = 0;
  virtual void shutdown() = 0;
  virtual int32_t standUp() = 0;
  virtual int32_t balanceStand() = 0;
  virtual int32_t move(float vx, float vy, float vyaw) = 0;
  virtual int32_t stopMove() = 0;
  virtual int32_t switchGait(int gait_id) = 0;
};

using SdkFactoryFn = std::function<std::shared_ptr<ChassisSdk>(bool simulation_mode, rclcpp::Logger)>;

std::shared_ptr<ChassisSdk> makeSimChassisSdk(rclcpp::Logger logger);
std::shared_ptr<ChassisSdk> makeUnitreeA2Sdk(rclcpp::Logger logger);

}  // namespace a2_cmd_vel_bridge

#endif  // A2_CMD_VEL_BRIDGE_CHASSIS_SDK_HPP
