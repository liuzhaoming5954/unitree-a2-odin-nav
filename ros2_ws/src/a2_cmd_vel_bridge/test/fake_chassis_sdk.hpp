#ifndef A2_CMD_VEL_BRIDGE_TEST_FAKE_CHASSIS_SDK_HPP
#define A2_CMD_VEL_BRIDGE_TEST_FAKE_CHASSIS_SDK_HPP

#include <mutex>
#include <string>
#include <vector>

#include "a2_cmd_vel_bridge/chassis_sdk.hpp"

namespace a2_cmd_vel_bridge::test
{

struct MoveCall
{
  float vx = 0.0f;
  float vy = 0.0f;
  float vyaw = 0.0f;
};

class FakeChassisSdk final : public ChassisSdk
{
public:
  bool init(const std::string& network_interface, StateCallback state_cb) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    init_interface_ = network_interface;
    state_cb_ = std::move(state_cb);
    return init_ok_;
  }

  void shutdown() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++shutdown_calls_;
  }

  int32_t standUp() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stand_up_calls_;
    return 0;
  }

  int32_t balanceStand() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++balance_stand_calls_;
    return 0;
  }

  int32_t move(float vx, float vy, float vyaw) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    moves_.push_back({vx, vy, vyaw});
    return move_result_;
  }

  int32_t stopMove() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stop_move_calls_;
    return 0;
  }

  int32_t switchGait(int gait_id) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gaits_.push_back(gait_id);
    return switch_gait_result_;
  }

  void emitState(const SportStateSnapshot& snapshot)
  {
    StateCallback cb;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cb = state_cb_;
    }
    if (cb)
    {
      cb(snapshot);
    }
  }

  void setInitOk(bool ok) { init_ok_ = ok; }
  void setSwitchGaitResult(int32_t res) { switch_gait_result_ = res; }

  std::vector<MoveCall> moves() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return moves_;
  }

  std::vector<int> gaits() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return gaits_;
  }

  int stopMoveCalls() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stop_move_calls_;
  }

  int standUpCalls() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stand_up_calls_;
  }

  int shutdownCalls() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return shutdown_calls_;
  }

  std::string initInterface() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return init_interface_;
  }

private:
  mutable std::mutex mutex_;
  StateCallback state_cb_;
  std::string init_interface_;
  std::vector<MoveCall> moves_;
  std::vector<int> gaits_;
  int stop_move_calls_ = 0;
  int stand_up_calls_ = 0;
  int balance_stand_calls_ = 0;
  int shutdown_calls_ = 0;
  bool init_ok_ = true;
  int32_t move_result_ = 0;
  int32_t switch_gait_result_ = 0;
};

}  // namespace a2_cmd_vel_bridge::test

#endif  // A2_CMD_VEL_BRIDGE_TEST_FAKE_CHASSIS_SDK_HPP
