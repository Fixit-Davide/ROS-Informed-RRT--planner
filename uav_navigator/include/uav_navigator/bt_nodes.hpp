// BehaviorTree.CPP nodes of the navigator's tree (behavior_trees/*.xml), built into the
// uav_navigator_bt_nodes plugin library.
//
// They run on the navigator's executor thread: the navigator ticks the tree from a timer, and
// the action and service callbacks they register arrive between ticks, so no locking is needed.
// The tree's blackboard holds:
//   node              rclcpp_lifecycle::LifecycleNode::WeakPtr  the navigator (clients, logs)
//   goal, goal_id     geometry_msgs::msg::Point, uint64_t       navigation goal in map_frame;
//                                                                goal_id changes with every goal
//   controller_state  uav_nav_msgs::msg::ControllerState        latest controller state
//   replans           int                                        blocked-path replans so far
//   max_altitude      double                                     top of the planning volume
//                                                                for this goal (0: bounds.max z)
//   error_msg         std::string                                why the tree failed
// and the entries the nodes share through their ports (path, segment, feedback).
#ifndef UAV_NAVIGATOR__BT_NODES_HPP_
#define UAV_NAVIGATOR__BT_NODES_HPP_

#include <chrono>
#include <deque>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "uav_nav_msgs/action/back_up.hpp"
#include "uav_nav_msgs/action/climb.hpp"
#include "uav_nav_msgs/action/compute_path.hpp"
#include "uav_nav_msgs/action/follow_path.hpp"
#include "uav_nav_msgs/action/wait.hpp"
#include "uav_nav_msgs/msg/controller_state.hpp"
#include "uav_nav_msgs/srv/get_replan_start.hpp"

namespace uav_navigator
{

// RUNNING until the controller hovers or follows a path (after takeoff), then SUCCESS.
class WaitForAirborne : public BT::StatefulActionNode
{
public:
  WaitForAirborne(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  bool airborne();
  rclcpp::Logger logger_;
};

// Plans the next piece of the flight when one is needed, and returns SUCCESS right away when
// none is: tick it every cycle (first child of a PipelineSequence) and it decides.
//
//  - new goal (goal_id differs from path_goal_id): plan from where the reference will be when
//    the plan is ready, or from the hold point when hovering. Preempts any plan in flight.
//  - the controller reports the flown segment blocked (replan_on_block): plan from just ahead
//    of the reference. Preempts a plan of the next segment, which would start beyond the block.
//  - the flown segment is not final and has less than replan_distance left: plan the next
//    segment from its end, so the vehicle never stops between segments.
//
// Each plan asks the controller for its start (get_replan_start), then the planner server for
// the path (compute_path), with solve_time doubled after every failure in a row (up to
// max_solve_time; the count resets when a plan succeeds or the goal changes). A failure
// returns FAILURE (wrap the node in RetryUntilSuccessful to retry); a failure while moving
// retries from ahead of the reference rather than from the end of the segment.
class PlanSegment : public BT::StatefulActionNode
{
public:
  using ComputePath = uav_nav_msgs::action::ComputePath;
  using GetReplanStart = uav_nav_msgs::srv::GetReplanStart;

  PlanSegment(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Kind { NONE, NEW_GOAL, NEXT_SEGMENT, BLOCKED };

  Kind needed();
  // True if the segment being flown is the newest path and the controller reports it blocked.
  bool currentSegmentBlocked();
  BT::NodeStatus start(Kind kind);
  void cancel();
  double solveTime() const;
  BT::NodeStatus fail(const std::string & why);

  rclcpp::Logger logger_;
  std::string map_frame_;
  rclcpp_action::Client<ComputePath>::SharedPtr plan_client_;
  rclcpp::Client<GetReplanStart>::SharedPtr start_client_;

  // The request in flight (only answers with the current seq_ count).
  uint64_t seq_{0};
  Kind kind_{Kind::NONE};
  uint64_t request_goal_id_{0};
  std::chrono::steady_clock::time_point request_time_;
  rclcpp_action::ClientGoalHandle<ComputePath>::SharedPtr plan_goal_;
  std::optional<ComputePath::Result> result_;
  std::optional<std::string> error_;

  uint64_t last_path_id_{0};  // id of the newest path this node produced
  int failures_{0};           // failed plans in a row (solve time doubles with each)
  uint64_t failures_goal_id_{0};
  // When the blocked-path replans of this goal happened, over the last blocked_window.
  std::deque<std::chrono::steady_clock::time_point> blocked_times_;
};

// Hands the newest path (path_id) to the controller server's follow_path action, sending a new
// goal whenever path_id changes; the controller splices it onto the reference. Publishes the
// accepted segment and its feedback for PlanSegment. SUCCESS when the controller reaches the
// end of a final path of the current goal; FAILURE when it gives up on a path (not airborne,
// pilot override, ...). A degenerate intermediate segment (INVALID_PATH) asks PlanSegment for a
// new plan from the hold point. Halting cancels the path: the controller brakes and hovers.
class FollowPath : public BT::StatefulActionNode
{
public:
  using Action = uav_nav_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  FollowPath(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override {return update();}
  BT::NodeStatus onRunning() override {return update();}
  void onHalted() override;

private:
  BT::NodeStatus update();
  bool send(const nav_msgs::msg::Path & path, uint64_t path_id, uint64_t path_goal_id, bool final);
  BT::NodeStatus fail(const std::string & why);

  rclcpp::Logger logger_;
  rclcpp_action::Client<Action>::SharedPtr client_;

  uint64_t seq_{0};            // answers to older sends are ignored
  uint64_t sent_id_{0};        // path_id of the last path sent
  uint64_t sent_goal_id_{0};   // goal_id that path belongs to
  bool sent_final_{true};
  bool pending_{false};        // sent, not accepted yet
  bool halted_{false};         // cancel a goal that gets accepted after a halt
  std::optional<std::string> rejected_;
  GoalHandle::SharedPtr goal_handle_;  // the accepted goal being flown
  uint64_t segment_id_{0}, segment_goal_id_{0};
  bool segment_final_{true};
  double distance_remaining_{0.0};
  bool blocked_{false};
  std::optional<GoalHandle::WrappedResult> result_;
};

// Runs one action of the behavior server (uav_behavior_server) and returns its outcome:
// SUCCESS when the behaviour succeeded, FAILURE when it failed, could not start or took longer
// than `timeout`. Halting cancels it (the controller brakes and hovers).
template<typename ActionT>
class BehaviorAction : public BT::StatefulActionNode
{
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  BehaviorAction(
    const std::string & name, const BT::NodeConfig & config, const std::string & default_action);
  static BT::PortsList basePorts(const std::string & default_action, double default_timeout);

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

protected:
  virtual typename ActionT::Goal makeGoal() = 0;
  virtual void onSuccess(const typename ActionT::Result &) {}
  rclcpp::Logger logger_;

private:
  BT::NodeStatus fail(const std::string & why);

  std::string action_name_;
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  uint64_t seq_{0};
  std::chrono::steady_clock::time_point started_;
  typename GoalHandle::SharedPtr goal_handle_;
  std::optional<typename GoalHandle::WrappedResult> result_;
  std::optional<std::string> rejected_;
};

// Climb straight up through free (and seen) space, then hover dwell_time. On success, writes
// raise_planning_to (when > 0) to planning_max_altitude: remap it to the max_altitude entry
// PlanSegment reads, so the plans after the climb may use the higher volume.
class Climb : public BehaviorAction<uav_nav_msgs::action::Climb>
{
public:
  Climb(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

protected:
  uav_nav_msgs::action::Climb::Goal makeGoal() override;
  void onSuccess(const uav_nav_msgs::action::Climb::Result & r) override;
};

// Fly back up to `distance` along the way the vehicle came.
class BackUp : public BehaviorAction<uav_nav_msgs::action::BackUp>
{
public:
  BackUp(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

protected:
  uav_nav_msgs::action::BackUp::Goal makeGoal() override;
};

// Hover until no moving object is within clear_radius, or for `duration` at most.
class Wait : public BehaviorAction<uav_nav_msgs::action::Wait>
{
public:
  Wait(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

protected:
  uav_nav_msgs::action::Wait::Goal makeGoal() override;
};

}  // namespace uav_navigator

#endif  // UAV_NAVIGATOR__BT_NODES_HPP_
