// The behavior server node against a fake controller (state topic and follow_path action) in
// the same process: a new request preempts the running behaviour instead of being refused, and
// a climb whose path stays blocked fails after blocked_timeout instead of waiting for the
// tree's timeout. Everything is spun from the test thread.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "uav_behavior_server/behavior_server.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/voxel_map.hpp"

using namespace std::chrono_literals;
using uav_behavior_server::BehaviorServer;
using Climb = BehaviorServer::Climb;
using Wait = BehaviorServer::Wait;
using FollowPath = BehaviorServer::FollowPath;
using ControllerState = BehaviorServer::ControllerState;

namespace
{

// Open space under a ceiling at 4 m, so a climb from 1 m finds room.
std::shared_ptr<const uav_nav_core::OccupancySnapshot> seenMap()
{
  uav_nav_core::MapOptions opt;
  opt.max_z = 10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> ceiling;
  for (double x = -3.0; x <= 3.0; x += 0.05) {
    for (double y = -3.0; y <= 3.0; y += 0.05) {ceiling.emplace_back(x, y, 4.05);}
  }
  for (double ox : {-0.3, 0.0, 0.3}) {
    for (double oy : {-0.3, 0.0, 0.3}) {map.insert(ceiling, {ox, oy, 1.0});}
  }
  return map.snapshot();
}

class BehaviorServerNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
      {"robot.size", std::vector<double>{0.6, 0.6, 0.4}},
      {"bounds.max", std::vector<double>{10.0, 10.0, 6.0}},
      {"blocked_timeout", 1.0},
      {"rate_hz", 20.0},
      // The full voxel_map message carries no seen layer; the climb geometry is tested in
      // test_behaviors.
      {"climb.require_seen", false},
    });
    server_ = std::make_shared<BehaviorServer>(opts);
    node_ = rclcpp::Node::make_shared("fake_controller");
    exec_.add_node(server_->get_node_base_interface());
    exec_.add_node(node_);

    state_pub_ = node_->create_publisher<ControllerState>(
      "/controller_server/state", rclcpp::QoS(1).transient_local());
    map_pub_ = node_->create_publisher<uav_nav_core::VoxelMap>(
      "voxel_map", uav_nav_core::voxelMapQoS());
    follow_srv_ = rclcpp_action::create_server<FollowPath>(
      node_, "follow_path",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>> gh) {
        follows_.push_back(gh);
      });
    climb_client_ = rclcpp_action::create_client<Climb>(node_, "climb");
    wait_client_ = rclcpp_action::create_client<Wait>(node_, "wait");

    ASSERT_EQ(server_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(server_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    hover();
    uav_nav_core::VoxelMap m;
    m.header.frame_id = "map";
    m.snapshot = seenMap();
    ASSERT_TRUE(spinUntil([this] {
        return climb_client_->action_server_is_ready() && wait_client_->action_server_is_ready() &&
               map_pub_->get_subscription_count() > 0;
      }));
    map_pub_->publish(m);
    spinFor(200ms);
  }

  void TearDown() override
  {
    server_->deactivate();
    server_->cleanup();
  }

  void hover()
  {
    ControllerState s;
    s.state = ControllerState::HOVER;
    s.position.z = s.hold_position.z = 1.0;
    state_pub_->publish(s);
  }

  template<typename Pred>
  bool spinUntil(Pred done, std::chrono::milliseconds timeout = 5s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some(10ms);
      if (done()) {return true;}
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  void spinFor(std::chrono::milliseconds d) {spinUntil([] {return false;}, d);}

  // Path `i` is being flown: wait for the server to see it accepted, as the controller
  // answers at once and reports at its own rate afterwards.
  void accepted(size_t i)
  {
    ASSERT_TRUE(spinUntil([&] {return follows_.size() > i;}));
    spinFor(200ms);
  }

  // Feedback for path `i` every 50 ms, like the controller, until `done` or `timeout`.
  template<typename Pred>
  bool reportUntil(size_t i, bool blocked, Pred done, std::chrono::milliseconds timeout)
  {
    auto fb = std::make_shared<FollowPath::Feedback>();
    fb->blocked = blocked;
    auto next = std::chrono::steady_clock::now();
    return spinUntil([&] {
        if (std::chrono::steady_clock::now() >= next && follows_[i]->is_active()) {
          follows_[i]->publish_feedback(fb);
          next += 50ms;
        }
        return done();
      }, timeout);
  }

  template<typename ActionT>
  struct Run
  {
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr handle;
    std::optional<typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult> result;
  };

  template<typename ActionT>
  std::shared_ptr<Run<ActionT>> send(
    typename rclcpp_action::Client<ActionT>::SharedPtr client, const typename ActionT::Goal & g)
  {
    auto run = std::make_shared<Run<ActionT>>();
    typename rclcpp_action::Client<ActionT>::SendGoalOptions o;
    o.goal_response_callback = [run](auto gh) {run->handle = gh;};
    o.result_callback = [run](const auto & r) {run->result = r;};
    client->async_send_goal(g, o);
    return run;
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<BehaviorServer> server_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ControllerState>::SharedPtr state_pub_;
  rclcpp::Publisher<uav_nav_core::VoxelMap>::SharedPtr map_pub_;
  rclcpp_action::Server<FollowPath>::SharedPtr follow_srv_;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>>> follows_;
  rclcpp_action::Client<Climb>::SharedPtr climb_client_;
  rclcpp_action::Client<Wait>::SharedPtr wait_client_;
};

}  // namespace

TEST_F(BehaviorServerNode, ANewRequestPreemptsTheRunningBehavior)
{
  Wait::Goal w;
  w.duration = 30.0;
  auto wait = send<Wait>(wait_client_, w);
  ASSERT_TRUE(spinUntil([&] {return wait->handle != nullptr;}));
  spinFor(100ms);
  ASSERT_FALSE(wait->result);

  // The tree timed the wait out and moved on: the climb runs, the wait ends.
  Climb::Goal c;
  c.height = 1.0;
  c.dwell_time = 0.1;
  auto climb = send<Climb>(climb_client_, c);
  ASSERT_TRUE(spinUntil([&] {return wait->result.has_value();}));
  ASSERT_TRUE(wait->result->result);
  EXPECT_EQ(wait->result->result->error_code, Wait::Result::CANCELED);
  EXPECT_NE(wait->result->result->error_msg.find("preempted by climb"), std::string::npos);

  // The climb was not refused: it hands its path to the controller.
  accepted(0);
  EXPECT_FALSE(climb->result);
  const auto & poses = follows_[0]->get_goal()->path.poses;
  ASSERT_EQ(poses.size(), 2u);
  EXPECT_GT(poses.back().pose.position.z, 1.5);
  // Done: the climb dwells, then succeeds.
  follows_[0]->succeed(std::make_shared<FollowPath::Result>());
  ASSERT_TRUE(spinUntil([&] {return climb->result.has_value();}));
  EXPECT_EQ(climb->result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(BehaviorServerNode, AClimbBlockedForTooLongFails)
{
  Climb::Goal c;
  c.height = 1.0;
  auto climb = send<Climb>(climb_client_, c);
  accepted(0);

  // A moving object holds the controller before the climb path.
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(reportUntil(0, true, [&] {return climb->result.has_value();}, 5s));
  const double took =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  EXPECT_GT(took, 0.9);
  EXPECT_LT(took, 2.5);
  ASSERT_TRUE(climb->result->result);
  EXPECT_EQ(climb->result->result->error_code, Climb::Result::CONTROLLER_FAILED);
  EXPECT_NE(climb->result->result->error_msg.find("blocked"), std::string::npos);
  // Its path was canceled: the controller brakes and hovers.
  EXPECT_TRUE(spinUntil([&] {return follows_[0]->is_canceling() || !follows_[0]->is_active();}));
}

TEST_F(BehaviorServerNode, ABlockThatClearsDoesNotFailTheClimb)
{
  Climb::Goal c;
  c.height = 1.0;
  c.dwell_time = 0.1;
  auto climb = send<Climb>(climb_client_, c);
  accepted(0);
  // Blocked 0.6 s, free, blocked 0.6 s again: never 1 s in a row.
  for (bool blocked : {true, false, true, false}) {
    reportUntil(0, blocked, [] {return false;}, 600ms);
  }
  EXPECT_FALSE(climb->result);
  follows_[0]->succeed(std::make_shared<FollowPath::Result>());
  ASSERT_TRUE(spinUntil([&] {return climb->result.has_value();}));
  EXPECT_EQ(climb->result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
