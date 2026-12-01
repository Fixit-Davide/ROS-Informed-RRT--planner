// Navigator: turns a goal (nav2_msgs/NavigateToPose action, or a PoseStamped on /goal_pose
// from RViz) into compute_path requests to the planner server and follow_path goals to the
// controller server by running a BehaviorTree.CPP tree, the way Nav2's bt_navigator does.
//
// The tree comes from bt.xml_file and is built once, at configure, from the node types in
// bt.plugin_libs (uav_navigator_bt_nodes: WaitForAirborne, PlanSegment, FollowPath; Nav2's
// control nodes such as PipelineSequence and RecoveryNode; BehaviorTree.CPP's own nodes).
// The plain tree (behavior_trees/navigate_segments.xml), the core of the others:
//
//  - waits for the controller to hover (takeoff) before the first plan;
//  - plans the next local segment while the current one still has replan_distance left, from
//    its end, so the vehicle never stops between segments;
//  - replans from just ahead of the reference when the controller reports the path blocked,
//    or when a new goal comes in while flying;
//  - retries failed plans with twice the solve time, up to 3 attempts, then has the controller
//    stop along the path (cancel) and aborts the navigation.
//
// The navigator only feeds the blackboard (goal, controller state, max_altitude), ticks the
// tree at bt.loop_rate_hz while a navigation runs, and reports its outcome.
//
// navigate_with_recovery.xml (the default) adds the recoveries of the behavior server: when
// planning still fails after the retries, wait for moving objects to pass, climb to see over
// what blocks the way (and let the next plans use the volume up to bounds.ceiling), or back up
// along the way flown, in turn, then try again.
//
// At the goal the vehicle lands (on_goal_reached: land; hover keeps it in the air): the
// controller's ~/land, PX4's Land mode. A goal that comes while it is on the ground after that
// asks the controller to take off again (~/takeoff). When the battery runs low
// (return_home.battery_remaining, or PX4's low-battery warning) the navigation in progress is
// aborted and the vehicle flies home (where it armed, at default_goal_altitude) the same way,
// around obstacles, and lands there; new goals are refused meanwhile. Without a home, or if
// home cannot be reached, it lands where it is. PX4's own battery failsafe (critical level:
// return straight home) stays behind this as the last resort.
//
// Goals have a height: NavigateToPose and /goal_pose use their z (clamped to bounds.min z ..
// bounds.ceiling; a z below bounds.min, like RViz's 2D goal, takes default_goal_altitude,
// which can be changed at runtime), and a point clicked in RViz (topics.clicked_point,
// "Publish Point" on the map voxels) gives a goal clicked_point_offset above it. A goal above
// bounds.max z raises the top of the planning volume to it.
#ifndef UAV_NAVIGATOR__NAVIGATOR_HPP_
#define UAV_NAVIGATOR__NAVIGATOR_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "uav_nav_msgs/msg/controller_state.hpp"

namespace uav_navigator
{

class Navigator : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using NavGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  using ControllerState = uav_nav_msgs::msg::ControllerState;

  explicit Navigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~Navigator() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  // ---- goals ----
  void goalTopicCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void acceptNavigation(const std::shared_ptr<NavGoalHandle> & gh);
  // Goal in map_frame, z defaulted and clamped to the bounds; nullopt if it cannot be used.
  std::optional<Eigen::Vector3d> toMapGoal(const geometry_msgs::msg::PoseStamped & pose);
  // Puts the goal on the blackboard; starts the tree, or lets the running one switch to it.
  void startNavigation(const Eigen::Vector3d & goal);
  void finishNavigation(bool success, uint16_t code, const std::string & msg);
  // Halts the tree (its nodes cancel what they started: the vehicle brakes and hovers).
  void stopNavigation(const std::string & why);
  // Refuses new goals while the vehicle returns home, or waits on the ground with a low
  // battery; true if refused.
  bool refuseWhileReturning(const std::string & source);
  void requestLand(const std::string & why);
  void requestTakeoff();
  // Battery low (return_home.*): abort what runs, fly home and land.
  void checkBattery();

  // ---- tree ----
  void tick();  // timer: navigation cancel, one tree tick, NavigateToPose feedback
  void tickTree();
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // ---- parameters ----
  std::string map_frame_, goal_topic_, controller_state_topic_, bt_xml_file_, clicked_topic_;
  std::vector<std::string> bt_plugin_libs_;
  Eigen::Vector3d bounds_min_, bounds_max_;
  double default_goal_altitude_{2.0}, loop_rate_{20.0}, state_timeout_{2.0};
  double ceiling_{4.0}, clicked_offset_{1.0};
  std::string on_goal_reached_{"land"};  // land or hover
  double return_battery_{0.25};          // return_home.battery_remaining (0: off)
  bool return_on_warning_{true};         // return_home.on_battery_warning
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_check_;
  int groot_port_{0};

  // ---- ROS interfaces ----
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_sub_;
  rclcpp::Subscription<ControllerState>::SharedPtr state_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr land_client_, takeoff_client_;
  std::string land_service_, takeoff_service_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr nav_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  // ---- behavior tree ----
  // Declared before the tree: the factory holds the plugin libraries the tree's nodes come from.
  std::unique_ptr<BT::BehaviorTreeFactory> factory_;
  BT::Blackboard::Ptr blackboard_;
  std::unique_ptr<BT::Tree> tree_;
  std::unique_ptr<BT::Groot2Publisher> groot_;

  // ---- navigation state (all on this node's executor thread) ----
  std::optional<Eigen::Vector3d> goal_;
  uint64_t goal_id_{0};           // bumped for every new goal
  bool navigating_{false};        // the tree is being ticked
  std::shared_ptr<NavGoalHandle> nav_goal_;  // null for goals from the topic
  rclcpp::Time nav_start_{0, 0, RCL_ROS_TIME};
  std::optional<ControllerState> controller_state_;
  std::optional<rclcpp::Time> last_state_time_;
  std::string last_result_;       // outcome of the last navigation, for diagnostics
  bool returning_home_{false};    // battery low: flying home, then landing
  std::optional<rclcpp::Time> last_takeoff_request_;
};

}  // namespace uav_navigator

#endif  // UAV_NAVIGATOR__NAVIGATOR_HPP_
