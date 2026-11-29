// The navigator running its behavior trees (behavior_trees/*.xml) against fake planner,
// controller and behavior servers in the same process. Everything is spun from
// the test thread, so the fakes need no locking; the test answers the requests itself.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "uav_nav_msgs/action/back_up.hpp"
#include "uav_nav_msgs/action/climb.hpp"
#include "uav_nav_msgs/action/compute_path.hpp"
#include "uav_nav_msgs/action/follow_path.hpp"
#include "uav_nav_msgs/action/wait.hpp"
#include "uav_nav_msgs/msg/controller_state.hpp"
#include "uav_nav_msgs/srv/get_replan_start.hpp"
#include "uav_navigator/navigator.hpp"

using namespace std::chrono_literals;
using ComputePath = uav_nav_msgs::action::ComputePath;
using FollowPath = uav_nav_msgs::action::FollowPath;
using GetReplanStart = uav_nav_msgs::srv::GetReplanStart;
using ControllerState = uav_nav_msgs::msg::ControllerState;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using Climb = uav_nav_msgs::action::Climb;
using BackUp = uav_nav_msgs::action::BackUp;
using Wait = uav_nav_msgs::action::Wait;

namespace
{

// An action server that records its goals: the test answers them.
template<typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr recordingServer(
  const rclcpp::Node::SharedPtr & node, const std::string & name,
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>> & goals)
{
  return rclcpp_action::create_server<ActionT>(
    node, name,
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [&goals](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> gh) {goals.push_back(gh);});
}

nav_msgs::msg::Path straightPath(double x0, double x1)
{
  nav_msgs::msg::Path p;
  p.header.frame_id = "map";
  for (double x : {x0, x1}) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = p.header;
    ps.pose.position.x = x;
    ps.pose.position.z = 2.0;
    p.poses.push_back(ps);
  }
  return p;
}

// What the planner and controller servers look like from the navigator.
class FakeServers
{
public:
  explicit FakeServers(const rclcpp::Node::SharedPtr & node)
  : node_(node)
  {
    state_pub_ = node->create_publisher<ControllerState>(
      "/controller_server/state", rclcpp::QoS(1).transient_local());
    replan_srv_ = node->create_service<GetReplanStart>(
      "/controller_server/get_replan_start",
      [this](const std::shared_ptr<GetReplanStart::Request> req,
      std::shared_ptr<GetReplanStart::Response> res) {
        starts.push_back(*req);
        res->start.z = 2.0;
      });
    plan_srv_ = rclcpp_action::create_server<ComputePath>(
      node, "compute_path",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputePath::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ComputePath>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<ComputePath>> gh) {
        plans.push_back(gh);
      });
    follow_srv_ = rclcpp_action::create_server<FollowPath>(
      node, "follow_path",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>> gh) {
        // Like the controller: a new path replaces the one being flown.
        if (!follows.empty() && follows.back()->is_active()) {
          auto r = std::make_shared<FollowPath::Result>();
          r->error_code = FollowPath::Result::REPLACED;
          follows.back()->abort(r);
        }
        follows.push_back(gh);
      });
    climb_srv_ = recordingServer<Climb>(node, "climb", climbs);
    back_up_srv_ = recordingServer<BackUp>(node, "back_up", back_ups);
    wait_srv_ = recordingServer<Wait>(node, "wait", waits);
  }

  void setState(uint8_t state)
  {
    ControllerState s;
    s.header.frame_id = "map";
    s.state = state;
    s.position.z = 2.0;
    state_pub_->publish(s);
  }

  void answerPlan(size_t i, bool final, double x0 = 0.0, double x1 = 8.0)
  {
    auto r = std::make_shared<ComputePath::Result>();
    r->path = straightPath(x0, x1);
    r->final = final;
    plans.at(i)->succeed(r);
  }

  void failPlan(size_t i)
  {
    auto r = std::make_shared<ComputePath::Result>();
    r->error_code = ComputePath::Result::NO_LOCAL_PATH;
    r->error_msg = "no local path";
    plans.at(i)->abort(r);
  }

  void feedback(size_t i, double distance_remaining, bool blocked = false)
  {
    auto fb = std::make_shared<FollowPath::Feedback>();
    fb->distance_remaining = distance_remaining;
    fb->speed = 1.0;
    fb->blocked = blocked;
    follows.at(i)->publish_feedback(fb);
  }

  void finishFollow(size_t i)
  {
    follows.at(i)->succeed(std::make_shared<FollowPath::Result>());
  }

  std::vector<GetReplanStart::Request> starts;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<ComputePath>>> plans;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowPath>>> follows;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<Climb>>> climbs;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<BackUp>>> back_ups;
  std::vector<std::shared_ptr<rclcpp_action::ServerGoalHandle<Wait>>> waits;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<ControllerState>::SharedPtr state_pub_;
  rclcpp::Service<GetReplanStart>::SharedPtr replan_srv_;
  rclcpp_action::Server<ComputePath>::SharedPtr plan_srv_;
  rclcpp_action::Server<FollowPath>::SharedPtr follow_srv_;
  rclcpp_action::Server<Climb>::SharedPtr climb_srv_;
  rclcpp_action::Server<BackUp>::SharedPtr back_up_srv_;
  rclcpp_action::Server<Wait>::SharedPtr wait_srv_;
};

}  // namespace

class NavigatorTree : public ::testing::Test
{
protected:
  virtual std::string treeFile() const {return "navigate_segments.xml";}

  void SetUp() override
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({
      {"bt.xml_file", std::string(TREE_DIR) + "/" + treeFile()},
      {"bounds.ceiling", 6.5},
    });
    navigator_ = std::make_shared<uav_navigator::Navigator>(opts);
    node_ = std::make_shared<rclcpp::Node>("fake_servers");
    fake_ = std::make_unique<FakeServers>(node_);
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
    exec_.add_node(navigator_->get_node_base_interface());
    exec_.add_node(node_);
    ASSERT_EQ(navigator_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(navigator_->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    fake_->setState(ControllerState::HOVER);
    ASSERT_TRUE(spinUntil([this]() {return nav_client_->action_server_is_ready();}));
    // Let the tree's clients discover the fake servers.
    spinFor(0.5);
  }

  void TearDown() override
  {
    navigator_->deactivate();
    navigator_->cleanup();
    navigator_->shutdown();
    exec_.remove_node(navigator_->get_node_base_interface());
    exec_.remove_node(node_);
  }

  template<typename Pred>
  bool spinUntil(Pred pred, double timeout = 5.0)
  {
    const auto t0 = std::chrono::steady_clock::now();
    while (!pred()) {
      exec_.spin_some(5ms);
      std::this_thread::sleep_for(1ms);
      if (std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(timeout)) {
        return false;
      }
    }
    return true;
  }

  void spinFor(double seconds)
  {
    const auto t0 = std::chrono::steady_clock::now();
    spinUntil(
      [&]() {return std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(seconds);},
      seconds + 1.0);
  }

  // Sends a NavigateToPose goal; the returned handle is set once the goal is accepted.
  void navigate(double x, double y, double z = 2.0)
  {
    NavigateToPose::Goal g;
    g.pose.header.frame_id = "map";
    g.pose.pose.position.x = x;
    g.pose.pose.position.y = y;
    g.pose.pose.position.z = z;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh) {
        nav_goals_.push_back(gh);
      };
    o.feedback_callback = [this](
      rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr,
      const std::shared_ptr<const NavigateToPose::Feedback> fb) {recoveries_ = fb->number_of_recoveries;};
    o.result_callback = [this](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
        nav_results_.push_back(r.code);
        nav_messages_.push_back(r.result ? r.result->error_msg : std::string());
      };
    const size_t n = nav_goals_.size();
    nav_client_->async_send_goal(g, o);
    ASSERT_TRUE(spinUntil([&]() {return nav_goals_.size() > n;}));
  }

  bool waitPlans(size_t n) {return spinUntil([&]() {return fake_->plans.size() >= n;});}
  // The fake server has the goal; give the navigator time to process the acceptance too
  // (feedback for a goal the client has not seen accepted yet is dropped).
  bool waitFollows(size_t n)
  {
    const bool ok = spinUntil([&]() {return fake_->follows.size() >= n;});
    spinFor(0.2);
    return ok;
  }
  bool waitResults(size_t n) {return spinUntil([&]() {return nav_results_.size() >= n;});}

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<uav_navigator::Navigator> navigator_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<FakeServers> fake_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  std::vector<rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr> nav_goals_;
  std::vector<rclcpp_action::ResultCode> nav_results_;
  std::vector<std::string> nav_messages_;
  int recoveries_{0};
};

TEST_F(NavigatorTree, ReachesTheGoalInOneSegment)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  ASSERT_EQ(fake_->starts.size(), 1u);
  EXPECT_FALSE(fake_->starts[0].from_end);
  EXPECT_NEAR(fake_->starts[0].lookahead_time, 0.7, 1e-9);  // solve_time + margin
  const auto goal = fake_->plans[0]->get_goal();
  EXPECT_DOUBLE_EQ(goal->goal.point.x, 8.0);
  EXPECT_DOUBLE_EQ(goal->solve_time, 0.5);
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  EXPECT_TRUE(fake_->follows[0]->get_goal()->final);
  fake_->feedback(0, 3.0);
  spinFor(0.3);
  EXPECT_EQ(fake_->plans.size(), 1u);  // final segment: nothing more to plan
  fake_->finishFollow(0);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(NavigatorTree, PlansTheNextSegmentFromTheEndOfThisOne)
{
  navigate(16.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, false);
  ASSERT_TRUE(waitFollows(1));
  EXPECT_FALSE(fake_->follows[0]->get_goal()->final);
  fake_->feedback(0, 7.0);
  spinFor(0.3);
  EXPECT_EQ(fake_->plans.size(), 1u);  // more than replan_distance (5 m) left
  fake_->feedback(0, 4.0);
  ASSERT_TRUE(waitPlans(2));
  ASSERT_EQ(fake_->starts.size(), 2u);
  EXPECT_TRUE(fake_->starts[1].from_end);
  fake_->answerPlan(1, true, 8.0, 16.0);
  ASSERT_TRUE(waitFollows(2));
  EXPECT_TRUE(fake_->follows[1]->get_goal()->final);
  // The first segment was replaced, not canceled: the vehicle never stopped.
  EXPECT_FALSE(fake_->follows[0]->is_canceling());
  fake_->finishFollow(1);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(NavigatorTree, ReplansWhenThePathIsBlocked)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  fake_->feedback(0, 6.0, true);
  ASSERT_TRUE(waitPlans(2));
  EXPECT_FALSE(fake_->starts[1].from_end);  // from just ahead of the reference
  // Still blocked while the replan runs: no second replan.
  fake_->feedback(0, 5.8, true);
  spinFor(0.3);
  EXPECT_EQ(fake_->plans.size(), 2u);
  fake_->answerPlan(1, true);
  ASSERT_TRUE(waitFollows(2));
  fake_->feedback(1, 5.0);
  spinFor(0.3);
  EXPECT_EQ(recoveries_, 1);
  fake_->finishFollow(1);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(NavigatorTree, RetriesWithDoubleTheSolveTimeThenAborts)
{
  navigate(8.0, 0.0);
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(waitPlans(i + 1));
    EXPECT_DOUBLE_EQ(fake_->plans[i]->get_goal()->solve_time, 0.5 * (1 << i));
    fake_->failPlan(i);
  }
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(fake_->plans.size(), 3u);
  EXPECT_TRUE(fake_->follows.empty());
}

TEST_F(NavigatorTree, StopsTheVehicleWhenTheNextSegmentCannotBePlanned)
{
  navigate(16.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, false);
  ASSERT_TRUE(waitFollows(1));
  fake_->feedback(0, 4.0);
  for (size_t i = 1; i <= 3; ++i) {
    ASSERT_TRUE(waitPlans(i + 1));
    // Retries start ahead of the reference, not at the end of the segment.
    EXPECT_EQ(fake_->starts[i].from_end, i == 1);
    fake_->failPlan(i);
  }
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(spinUntil([&]() {return fake_->follows[0]->is_canceling();}));
}

TEST_F(NavigatorTree, CancelStopsTheVehicle)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  nav_client_->async_cancel_goal(nav_goals_[0]);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(spinUntil([&]() {return fake_->follows[0]->is_canceling();}));
}

TEST_F(NavigatorTree, WaitsForTakeoff)
{
  fake_->setState(ControllerState::TAKEOFF);
  spinFor(0.2);
  navigate(8.0, 0.0);
  spinFor(0.5);
  EXPECT_TRUE(fake_->plans.empty());
  fake_->setState(ControllerState::HOVER);
  ASSERT_TRUE(waitPlans(1));
}

TEST_F(NavigatorTree, NewGoalWhileFlyingKeepsFollowingUntilTheNewPath)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  fake_->feedback(0, 6.0);
  navigate(0.0, 8.0);
  ASSERT_TRUE(waitResults(1));  // the first navigation is replaced
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::ABORTED);
  ASSERT_TRUE(waitPlans(2));
  EXPECT_DOUBLE_EQ(fake_->plans[1]->get_goal()->goal.point.y, 8.0);
  EXPECT_FALSE(fake_->starts[1].from_end);
  EXPECT_FALSE(fake_->follows[0]->is_canceling());  // still flying the old path
  fake_->answerPlan(1, true);
  ASSERT_TRUE(waitFollows(2));
  fake_->finishFollow(1);
  ASSERT_TRUE(waitResults(2));
  EXPECT_EQ(nav_results_[1], rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(NavigatorTree, OldFinalPathEndingDoesNotFinishTheNewGoal)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  navigate(0.0, 8.0);
  ASSERT_TRUE(waitPlans(2));
  fake_->finishFollow(0);  // the old path ends while the new goal is being planned
  spinFor(0.3);
  ASSERT_EQ(nav_results_.size(), 1u);  // only the replaced first navigation
  fake_->answerPlan(1, true);
  ASSERT_TRUE(waitFollows(2));
  fake_->finishFollow(1);
  ASSERT_TRUE(waitResults(2));
  EXPECT_EQ(nav_results_[1], rclcpp_action::ResultCode::SUCCEEDED);
}

// The example recovery tree: after 3 failed plans the vehicle hovers for 3 s, then the
// navigation starts again from the hover point instead of being aborted.
class NavigatorWaitAndRetryTree : public NavigatorTree
{
protected:
  std::string treeFile() const override {return "navigate_segments_wait_and_retry.xml";}
};

TEST_F(NavigatorWaitAndRetryTree, HoversWaitsAndPlansAgain)
{
  navigate(8.0, 0.0);
  for (size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(waitPlans(i + 1));
    fake_->failPlan(i);
  }
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(waitPlans(4));
  EXPECT_GT(std::chrono::steady_clock::now() - t0, 2.5s);
  EXPECT_TRUE(nav_results_.empty());
  // Still failures in a row: the longest solve time (max_solve_time), not more.
  EXPECT_DOUBLE_EQ(fake_->plans[3]->get_goal()->solve_time, 2.0);
  fake_->answerPlan(3, true);
  ASSERT_TRUE(waitFollows(1));
  fake_->finishFollow(0);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::SUCCEEDED);
}

// The default tree: after 3 failed plans, a recovery (wait, climb, back up in turn), then
// planning again from the hover point.
class NavigatorRecoveryTree : public NavigatorTree
{
protected:
  std::string treeFile() const override {return "navigate_with_recovery.xml";}

  void failPlans(size_t from, size_t n)
  {
    for (size_t i = from; i < from + n; ++i) {
      ASSERT_TRUE(waitPlans(i + 1));
      fake_->failPlan(i);
    }
  }
  template<typename V>
  bool waitFor(const V & v, size_t n) {return spinUntil([&]() {return v.size() >= n;});}
};

TEST_F(NavigatorRecoveryTree, RecoveriesInTurnAndClimbRaisesThePlanningVolume)
{
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  EXPECT_DOUBLE_EQ(fake_->plans[0]->get_goal()->max_altitude, 0.0);
  failPlans(0, 3);
  // 1st recovery: wait for moving objects to pass.
  ASSERT_TRUE(waitFor(fake_->waits, 1));
  EXPECT_DOUBLE_EQ(fake_->waits[0]->get_goal()->clear_radius, 4.0);
  auto wr = std::make_shared<Wait::Result>();
  wr->cleared = true;
  fake_->waits[0]->succeed(wr);
  failPlans(3, 3);
  // 2nd: climb to look; the plans after it may use the volume up to 6.5 m.
  ASSERT_TRUE(waitFor(fake_->climbs, 1));
  EXPECT_DOUBLE_EQ(fake_->climbs[0]->get_goal()->height, 2.0);
  EXPECT_TRUE(fake_->back_ups.empty());
  auto cr = std::make_shared<Climb::Result>();
  cr->climbed = 2.0;
  cr->altitude = 4.0;
  fake_->climbs[0]->succeed(cr);
  ASSERT_TRUE(waitPlans(7));
  EXPECT_DOUBLE_EQ(fake_->plans[6]->get_goal()->max_altitude, 6.5);
  EXPECT_TRUE(nav_results_.empty());
  fake_->answerPlan(6, true);
  ASSERT_TRUE(waitFollows(1));
  fake_->finishFollow(0);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::SUCCEEDED);
  // A new goal starts from the usual volume again.
  navigate(0.0, 5.0);
  ASSERT_TRUE(waitPlans(8));
  EXPECT_DOUBLE_EQ(fake_->plans[7]->get_goal()->max_altitude, 0.0);
}

TEST_F(NavigatorRecoveryTree, AFailedRecoveryHandsOverToTheNext)
{
  navigate(8.0, 0.0);
  failPlans(0, 3);
  ASSERT_TRUE(waitFor(fake_->waits, 1));
  fake_->waits[0]->succeed(std::make_shared<Wait::Result>());
  failPlans(3, 3);
  ASSERT_TRUE(waitFor(fake_->climbs, 1));
  auto cr = std::make_shared<Climb::Result>();
  cr->error_code = Climb::Result::NO_SPACE;
  cr->error_msg = "no free, seen space above";
  fake_->climbs[0]->abort(cr);
  // Back up right away, in the same recovery.
  ASSERT_TRUE(waitFor(fake_->back_ups, 1));
  EXPECT_DOUBLE_EQ(fake_->back_ups[0]->get_goal()->distance, 3.0);
  EXPECT_EQ(fake_->plans.size(), 6u);
  fake_->back_ups[0]->succeed(std::make_shared<BackUp::Result>());
  ASSERT_TRUE(waitPlans(7));
  // The climb failed: the volume was not raised.
  EXPECT_DOUBLE_EQ(fake_->plans[6]->get_goal()->max_altitude, 0.0);
  // The round goes on from the first recovery again.
  failPlans(6, 3);
  ASSERT_TRUE(waitFor(fake_->waits, 2));
  EXPECT_TRUE(nav_results_.empty());
}

TEST_F(NavigatorRecoveryTree, CancelDuringARecoveryCancelsIt)
{
  navigate(8.0, 0.0);
  failPlans(0, 3);
  ASSERT_TRUE(waitFor(fake_->waits, 1));
  nav_client_->async_cancel_goal(nav_goals_.back());
  ASSERT_TRUE(spinUntil([&]() {return fake_->waits[0]->is_canceling();}));
  fake_->waits[0]->canceled(std::make_shared<Wait::Result>());
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::CANCELED);
}

TEST_F(NavigatorRecoveryTree, PX4TakeoverEndsTheNavigationWithoutRecoveries)
{
  // PX4's failsafe took over: no wait, climb or back up may command the vehicle now.
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, true);
  ASSERT_TRUE(waitFollows(1));
  auto r = std::make_shared<FollowPath::Result>();
  r->error_code = FollowPath::Result::FAILSAFE;
  r->error_msg = "PX4 failsafe: battery critical (7 %)";
  fake_->follows[0]->abort(r);
  ASSERT_TRUE(waitResults(1));
  EXPECT_EQ(nav_results_[0], rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(nav_messages_[0], "PX4 failsafe: battery critical (7 %)");
  spinFor(0.5);
  EXPECT_TRUE(fake_->waits.empty());
  EXPECT_TRUE(fake_->climbs.empty());
  EXPECT_TRUE(fake_->back_ups.empty());
  EXPECT_EQ(fake_->plans.size(), 1u);
  // The next goal starts afresh.
  navigate(4.0, 0.0);
  ASSERT_TRUE(waitPlans(2));
}

TEST_F(NavigatorRecoveryTree, PathsBlockedOverAndOverStartARecovery)
{
  // Every new path is blocked at once: after 5 blocked replans in a few seconds the
  // recoveries take over instead of a sixth plan.
  navigate(8.0, 0.0);
  ASSERT_TRUE(waitPlans(1));
  fake_->answerPlan(0, false);
  for (size_t i = 0; i < 4; ++i) {
    ASSERT_TRUE(waitFollows(i + 1));
    fake_->feedback(i, 6.0, true);
    ASSERT_TRUE(waitPlans(i + 2));
    fake_->answerPlan(i + 1, false);
  }
  ASSERT_TRUE(waitFollows(5));
  fake_->feedback(4, 6.0, true);
  ASSERT_TRUE(waitFor(fake_->waits, 1));
  EXPECT_EQ(fake_->plans.size(), 5u);
}

TEST_F(NavigatorRecoveryTree, GoalsHaveAHeight)
{
  // Above bounds.max z (4 m): the goal raises the planning volume to its height.
  navigate(8.0, 0.0, 5.5);
  ASSERT_TRUE(waitPlans(1));
  EXPECT_DOUBLE_EQ(fake_->plans[0]->get_goal()->goal.point.z, 5.5);
  EXPECT_DOUBLE_EQ(fake_->plans[0]->get_goal()->max_altitude, 5.5);
  // Above bounds.ceiling: clamped to it.
  navigate(8.0, 0.0, 9.0);
  ASSERT_TRUE(waitPlans(2));
  EXPECT_DOUBLE_EQ(fake_->plans[1]->get_goal()->goal.point.z, 6.5);
  // Without a height: default_goal_altitude, which can be changed at runtime.
  ASSERT_TRUE(navigator_->set_parameter(rclcpp::Parameter("default_goal_altitude", 3.0)).successful);
  navigate(8.0, 0.0, 0.0);
  ASSERT_TRUE(waitPlans(3));
  EXPECT_DOUBLE_EQ(fake_->plans[2]->get_goal()->goal.point.z, 3.0);
  EXPECT_DOUBLE_EQ(fake_->plans[2]->get_goal()->max_altitude, 0.0);
  // A point clicked in RViz: clicked_point_offset (1 m) above it.
  auto pub = node_->create_publisher<geometry_msgs::msg::PointStamped>("/clicked_point", 1);
  ASSERT_TRUE(spinUntil([&]() {return pub->get_subscription_count() > 0;}));
  geometry_msgs::msg::PointStamped pt;
  pt.header.frame_id = "map";
  pt.point.x = 4.0;
  pt.point.y = -2.0;
  pt.point.z = 2.4;
  pub->publish(pt);
  ASSERT_TRUE(waitPlans(4));
  EXPECT_DOUBLE_EQ(fake_->plans[3]->get_goal()->goal.point.x, 4.0);
  EXPECT_DOUBLE_EQ(fake_->plans[3]->get_goal()->goal.point.z, 3.4);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
