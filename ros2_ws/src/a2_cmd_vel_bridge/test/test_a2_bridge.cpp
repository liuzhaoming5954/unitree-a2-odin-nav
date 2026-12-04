#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "a2_cmd_vel_bridge/a2_bridge.hpp"
#include "fake_chassis_sdk.hpp"

using namespace std::chrono_literals;
using a2_cmd_vel_bridge::A2Bridge;
using a2_cmd_vel_bridge::BridgeState;
using a2_cmd_vel_bridge::SportStateSnapshot;
using a2_cmd_vel_bridge::test::FakeChassisSdk;

namespace
{

class ManualClock
{
public:
  std::chrono::steady_clock::time_point now() const
  {
    return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(ns_.load()));
  }

  void advance(double seconds)
  {
    ns_ += static_cast<int64_t>(seconds * 1e9);
  }

private:
  std::atomic<int64_t> ns_{1000LL * 1000000000LL};
};

class A2BridgeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void TearDown() override
  {
    if (bridge_)
    {
      bridge_->shutdown();
    }
    bridge_.reset();
    climb_client_.reset();
    cmd_pub_.reset();
    estop_pub_.reset();
    status_sub_.reset();
    state_sub_.reset();
    executor_.reset();
    node_.reset();
  }

  void start(std::vector<rclcpp::Parameter> params = {})
  {
    static int counter = 0;
    params.emplace_back("cmd_vel_topic", "cmd_vel");
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    options.use_intra_process_comms(false);
    node_ = std::make_shared<rclcpp::Node>(
        "a2_cmd_vel_bridge", "/a2_test_" + std::to_string(counter++), options);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);

    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    estop_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/a2/estop", 10);
    status_sub_ = node_->create_subscription<std_msgs::msg::String>(
        "/a2/bridge_status", rclcpp::QoS(10).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          statuses_.push_back(msg->data);
        });
    state_sub_ = node_->create_subscription<std_msgs::msg::Float32MultiArray>(
        "/a2/sport_mode_state", 10,
        [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
          states_.push_back(*msg);
        });
    climb_client_ = node_->create_client<std_srvs::srv::SetBool>("/a2/set_climb_mode");

    bridge_ = std::make_unique<A2Bridge>(node_, sdk_, [this] { return clock_.now(); });
    ASSERT_TRUE(bridge_->init());
    spinBriefly();
  }

  void spinBriefly()
  {
    for (int i = 0; i < 6; ++i)
    {
      executor_->spin_some();
      std::this_thread::sleep_for(2ms);
    }
  }

  void publishCmd(double vx, double vy, double wz)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.angular.z = wz;
    cmd_pub_->publish(msg);
    spinBriefly();
  }

  void publishEstop(bool engaged)
  {
    std_msgs::msg::Bool msg;
    msg.data = engaged;
    estop_pub_->publish(msg);
    spinBriefly();
  }

  bool callClimbMode(bool enable, std::string* msg_out = nullptr)
  {
    EXPECT_TRUE(climb_client_->wait_for_service(2s));
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = enable;
    auto future = climb_client_->async_send_request(req);
    EXPECT_EQ(executor_->spin_until_future_complete(future, 2s),
              rclcpp::FutureReturnCode::SUCCESS);
    auto res = future.get();
    if (msg_out != nullptr)
    {
      *msg_out = res->message;
    }
    return res->success;
  }

  std::shared_ptr<FakeChassisSdk> sdk_ = std::make_shared<FakeChassisSdk>();
  ManualClock clock_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr state_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr climb_client_;
  std::unique_ptr<A2Bridge> bridge_;
  std::vector<std::string> statuses_;
  std::vector<std_msgs::msg::Float32MultiArray> states_;
};

TEST_F(A2BridgeTest, SafeDefaultsDoNotStandUpOrMoveOnInit)
{
  start();
  EXPECT_FALSE(bridge_->params().stand_on_start);
  EXPECT_EQ(bridge_->state(), BridgeState::IDLE);
  EXPECT_EQ(sdk_->standUpCalls(), 0);
  EXPECT_TRUE(sdk_->moves().empty());

  bridge_->step();
  EXPECT_EQ(bridge_->state(), BridgeState::IDLE);
  EXPECT_TRUE(sdk_->moves().empty());
}

TEST_F(A2BridgeTest, ClampsVelocitiesAndAppliesDeadzone)
{
  start();

  // Below deadzone (0.02) -> treated as zero without forwarding Move()
  publishCmd(0.015, -0.019, 0.01);
  bridge_->step();
  EXPECT_TRUE(sdk_->moves().empty());
  EXPECT_EQ(bridge_->state(), BridgeState::IDLE);

  // Exceeds forward, lateral, and yaw bounds -> clamped to [min_vx, max_linear_vel], +-max_vy, +-max_angular_vel
  publishCmd(1.2, -0.8, 1.5);
  bridge_->step();
  ASSERT_EQ(sdk_->moves().size(), 1u);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vx, 0.6f);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vy, -0.3f);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vyaw, 0.5f);
  EXPECT_EQ(bridge_->state(), BridgeState::MOVING);

  // Reverse limit & NaN safety
  publishCmd(-0.9, std::numeric_limits<double>::quiet_NaN(), -1.2);
  bridge_->step();
  ASSERT_EQ(sdk_->moves().size(), 2u);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vx, -0.3f);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vy, 0.0f);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vyaw, -0.5f);

  // Zero / deadzone command while moving -> triggers StopMove() and transitions to IDLE
  const int stops_before = sdk_->stopMoveCalls();
  publishCmd(0.0, 0.0, 0.01);
  bridge_->step();
  EXPECT_EQ(sdk_->stopMoveCalls(), stops_before + 1);
  EXPECT_EQ(bridge_->state(), BridgeState::IDLE);
}

TEST_F(A2BridgeTest, WatchdogTimeoutCallsStopMoveAndRecoversOnFreshCmd)
{
  start();
  publishCmd(0.3, 0.0, 0.0);
  bridge_->step();
  EXPECT_EQ(bridge_->state(), BridgeState::MOVING);

  const int stops_before = sdk_->stopMoveCalls();
  clock_.advance(0.45);
  bridge_->step();
  EXPECT_EQ(bridge_->state(), BridgeState::WATCHDOG_TIMEOUT);
  EXPECT_EQ(sdk_->stopMoveCalls(), stops_before + 1);

  // Repeated step while timed out should not spam StopMove()
  clock_.advance(0.10);
  bridge_->step();
  EXPECT_EQ(sdk_->stopMoveCalls(), stops_before + 1);

  // Fresh command resumes MOVING
  publishCmd(0.25, 0.1, 0.0);
  bridge_->step();
  EXPECT_EQ(bridge_->state(), BridgeState::MOVING);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vx, 0.25f);
  EXPECT_FLOAT_EQ(sdk_->moves().back().vy, 0.1f);
}

TEST_F(A2BridgeTest, EstopStopsImmediatelyAndRequiresFreshCommandAfterRelease)
{
  start();
  publishCmd(0.4, 0.0, 0.1);
  bridge_->step();
  EXPECT_EQ(bridge_->state(), BridgeState::MOVING);

  const int stops_before = sdk_->stopMoveCalls();
  publishEstop(true);
  EXPECT_TRUE(bridge_->estopActive());
  EXPECT_EQ(bridge_->state(), BridgeState::ESTOP);
  EXPECT_EQ(sdk_->stopMoveCalls(), stops_before + 1);

  // Any cmd_vel while estop is active is ignored
  const size_t moves_before = sdk_->moves().size();
  publishCmd(0.5, 0.0, 0.0);
  bridge_->step();
  EXPECT_EQ(sdk_->moves().size(), moves_before);
  EXPECT_EQ(bridge_->state(), BridgeState::ESTOP);

  // Releasing estop returns to IDLE without replaying previous velocity
  publishEstop(false);
  EXPECT_FALSE(bridge_->estopActive());
  EXPECT_EQ(bridge_->state(), BridgeState::IDLE);
  bridge_->step();
  EXPECT_EQ(sdk_->moves().size(), moves_before);
}

TEST_F(A2BridgeTest, ClimbModeServiceSwitchesGait)
{
  start();
  std::string msg;
  EXPECT_TRUE(callClimbMode(true, &msg));
  EXPECT_TRUE(callClimbMode(false, &msg));
  ASSERT_EQ(sdk_->gaits().size(), 2u);
  EXPECT_EQ(sdk_->gaits()[0], 5);
  EXPECT_EQ(sdk_->gaits()[1], 3);

  sdk_->setSwitchGaitResult(-1);
  EXPECT_FALSE(callClimbMode(true, &msg));
}

TEST_F(A2BridgeTest, ShutdownCallsStopMoveAndSdkShutdownOnce)
{
  start();
  publishCmd(0.2, 0.0, 0.0);
  bridge_->step();
  const int stops_before = sdk_->stopMoveCalls();

  bridge_->shutdown();
  bridge_->shutdown();
  EXPECT_EQ(sdk_->stopMoveCalls(), stops_before + 1);
  EXPECT_EQ(sdk_->shutdownCalls(), 1);
}

TEST_F(A2BridgeTest, SportStateSnapshotIsRepublished)
{
  start();
  SportStateSnapshot snap;
  snap.mode = 3;
  snap.gait_type = 5;
  snap.velocity = {0.2f, 0.0f, 0.0f};
  snap.yaw_speed = 0.1f;
  sdk_->emitState(snap);
  spinBriefly();

  ASSERT_FALSE(states_.empty());
  ASSERT_EQ(states_.back().data.size(), 19u);
  EXPECT_FLOAT_EQ(states_.back().data[1], 3.0f);
  EXPECT_FLOAT_EQ(states_.back().data[2], 5.0f);
  EXPECT_FLOAT_EQ(states_.back().data[3], 0.2f);
  EXPECT_FLOAT_EQ(states_.back().data[6], 0.1f);
}

}  // namespace
