// Controller server: the only node that talks to PX4. It streams offboard setpoints at
// rate_hz (hold, takeoff, hover, path following), serves the follow_path action and the
// get_replan_start service, and checks the path ahead against the zero-copy map from the map
// server, braking before a newly blocked section and reporting it in the action feedback.
// Moving objects from the perception node (dynamic_obstacles.topic) count as blocks too where
// they will be while the reference may get to each point of the path (dynamic_obstacles.timed:
// uav_nav_core::MovingObjects, by the arc length from the reference), or as boxes swept along
// their velocity over all of dynamic_obstacles.prediction_time (timed: false). One coming at the
// vehicle itself (braking does not help then) moves it out of the way: the dodge.
// How the reference moves along the path is up to the path follower plugin
// (uav_nav_core::PathFollower, loaded with pluginlib from path_follower.plugin).
//
// PX4 is driven either through OFFBOARD mode (px4.interface: offboard) or as a flight mode
// of its own registered with the PX4 ROS 2 Interface Library (external_mode, see
// px4_mode.hpp). Either way the server reads PX4's answers to its commands, and its battery,
// estimator, land detector and failsafe state: it does not arm a vehicle that is not fit to
// fly, and ends the path with the reason when PX4's failsafe takes over.
#ifndef UAV_CONTROLLER_SERVER__CONTROLLER_SERVER_HPP_
#define UAV_CONTROLLER_SERVER__CONTROLLER_SERVER_HPP_

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "uav_controller_server/px4_frames.hpp"
#include "uav_controller_server/px4_link.hpp"
#include "uav_controller_server/safety_filter.hpp"
#include "uav_controller_server/px4_mode.hpp"
#include "uav_nav_core/arc_length_path.hpp"
#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"
#include "uav_nav_core/path_follower.hpp"
#include "uav_nav_core/voxel_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"
#include "uav_nav_msgs/action/follow_path.hpp"
#include "uav_nav_msgs/msg/controller_state.hpp"
#include "uav_nav_msgs/srv/get_replan_start.hpp"

namespace uav_controller_server
{

class ControllerServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using FollowPath = uav_nav_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;
  using State = uav_nav_msgs::msg::ControllerState;

  explicit ControllerServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ControllerServer() override = default;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  // ---- callbacks (all on this node's executor thread: no locking needed) ----
  void odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void statusCallback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void ackCallback(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg);
  void subscribeHealth(const rclcpp::QoS & qos);
  void mapCallback(std::shared_ptr<const uav_nav_core::VoxelMap> map);
  void controlLoop();
  void blockCheck();
  void acceptPath(const std::shared_ptr<GoalHandle> & gh);
  void replanStart(
    const std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Response> res);

  // ---- path following ----
  // Start following waypoints; while moving, the new path is spliced onto the reference.
  // Returns false if there is nothing to follow (degenerate path).
  bool startPath(const std::vector<Eigen::Vector3d> & waypoints);
  void followPath(double dt);
  // Forget the path (and any braking, block or cancel state attached to it).
  void clearPath();
  bool following() const {return path_ && !path_->empty();}
  double stopArcLength() const {return brake_s_ ? *brake_s_ : path_->length();}
  // stopArcLength, moved before unseen space ahead (seen_space.*).
  double stopBeforeUnseen(double s_stop);
  void enterHover(const Eigen::Vector3d & p);
  // Ends the active goal (if any) with the given outcome.
  void finishGoal(bool success, uint16_t code, const std::string & msg, bool canceled = false);
  void publishFeedback();
  void publishState(bool force);
  void publishTrajectory();

  // ---- PX4 ----
  void publishOffboardControlMode();
  // Dodge: when staying put does not keep the vehicle clear of the moving objects over
  // dodge.horizon (each where it will be then), the commanded position moves aside, up or
  // down, whichever move stays clearest (chooseDodge: through free space, within bounds.min
  // z and bounds.ceiling); back to the path once nothing has come at it for
  // dodge.hold_time and the way back stays clear.
  void updateDodge(const rclcpp::Time & t, double dt);
  // The safety filter (safety_filter.hpp) on the velocity commanded with the dodge, v_base:
  // returns the velocity to send and moves safety_offset_ by the difference.
  Eigen::Vector3d safetyFilter(const Eigen::Vector3d & v_base, double dt);
  // Hovering with something in the vehicle's own box (the map: a large object that moved into
  // it, too big to be tracked as moving, like a turning bar): move the hold point out the
  // shortest way, up or to the side, through free space.
  void escapeIfOccupied();
  void land(std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void takeoff(std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void updateLanding(const rclcpp::Time & t);
  void publishSetpoint(
    const Eigen::Vector3d & pos_world, double yaw_world,
    const std::optional<Eigen::Vector3d> & vel_world = std::nullopt,
    const std::optional<Eigen::Vector3d> & acc_world = std::nullopt);
  // unset_rest: param3..7 NaN ("unchanged", "here"), for the navigation commands.
  void publishVehicleCommand(uint32_t command, float p1 = 0.f, float p2 = 0.f, bool unset_rest = false);
  // Select the controller's PX4 mode and arm, each command when its retry is due.
  void engageModeAndArm();
  bool externalMode() const {return px4_mode_ != nullptr;}
  // The vehicle is in the controller's mode: OFFBOARD, or the registered external mode.
  bool inControlMode() const;
  bool isOffboard() const;
  bool isArmed() const;
  bool airborneByLandDetector() const;
  std::string modeLabel() const;
  // Why PX4's failsafe took over: the failsafe flags that were not set in normal flight,
  // the battery level and the estimator.
  std::vector<std::string> takeoverReasons() const;
  // Ends the path with FAILSAFE and the reasons, once they are known or the time is up.
  // now: without waiting any longer for the reason.
  void reportFailsafe(const rclcpp::Time & t, bool now = false);
  static constexpr double kFailsafeReportTime = 1.0;  // [s]
  // Ends the path and hovers when PX4 has no valid position estimate any more.
  void checkNavigationHealth();
  // timestamp of messages to PX4: 0 lets PX4 stamp them on arrival (its clock is not ROS's).
  uint64_t px4Timestamp() const {return 0;}
  void requestMapReset();
  // /diagnostics: PX4 link (odometry and status age, mode, arming), map age, path following.
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // ---- parameters ----
  std::string map_frame_;
  WorldFrame world_frame_{WorldFrame::NWU};
  Eigen::Vector3d robot_size_;
  double min_altitude_{0.5};   // bounds.min z: above this the vehicle counts as airborne
  double control_rate_{20.0}, block_check_rate_{2.0}, check_resolution_{0.1};
  double acceptance_radius_{0.3}, takeoff_altitude_{2.0}, stop_margin_{0.5};
  // clearance_speed.*: the follower's speed at a path vertex at most min_speed + per_metre *
  // the robot box's clearance there (per_metre 0: off). Close to a wall the vehicle's
  // tracking error (PX4's overshoot, a gust) has less room.
  double clearance_min_speed_{0.6}, clearance_per_metre_{0.0};
  double clearance_cap_{std::numeric_limits<double>::infinity()};  // lowest cap on the path
  std::string follower_type_;
  bool auto_arm_{false}, reset_map_on_takeoff_{true};
  int target_system_{1}, target_component_{1};
  std::string t_odom_, t_status_, t_offboard_, t_setpoint_, t_command_, t_map_, reset_service_;
  std::string t_ack_, t_battery_, t_land_, t_local_position_, t_failsafe_flags_;
  std::string px4_interface_{"external_mode"}, mode_name_{"UAV Nav"};
  float min_battery_to_fly_{0.3f};
  uint8_t refuse_battery_warning_{1};  // BatteryStatus::WARNING_LOW
  std::string t_map_updates_, map_source_;
  double odom_timeout_{0.5}, status_timeout_{3.0}, map_timeout_{3.0};  // [s] diagnostics
  std::string obstacles_topic_;  // dynamic_obstacles.topic (empty: off)
  double obstacles_timeout_{0.5}, prediction_time_{2.0}, obstacle_margin_{0.1};
  bool timed_obstacles_{true};      // dynamic_obstacles.timed
  uav_nav_core::Arrival arrival_;   // dynamic_obstacles.arrival.*
  bool dodge_enabled_{true};
  double dodge_ceiling_{0.0}, dodge_horizon_{1.5}, dodge_margin_{0.3};
  double dodge_climb_rate_{1.0}, dodge_descent_rate_{0.4}, dodge_hold_time_{1.0};
  double dodge_delay_{0.3};
  bool escape_enabled_{true};
  double escape_max_distance_{2.0}, escape_margin_{0.3}, escape_trigger_margin_{0.15};
  // The hold point last checked, and whether its box has been free there since.
  Eigen::Vector3d escape_hold_{Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN())};
  bool escape_armed_{false};
  // seen_space.*: the stop point stays before the first part of the path the sensors have
  // not seen (less than min_fraction of the robot box), looking check_distance ahead, but at
  // least lead ahead of the reference (into unseen space at a crawl, ~0.6 m/s for 0.5 m).
  bool seen_enabled_{true};
  double seen_min_fraction_{0.6}, seen_lead_{0.5}, seen_check_distance_{6.0};
  double seen_climb_lead_{1.0};  // seen_space.climb_lead: the lead on a steep climb

  // ---- ROS interfaces ----
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<px4_msgs::msg::FailsafeFlags>::SharedPtr failsafe_sub_;
  std::unique_ptr<Px4ExternalMode> px4_mode_;   // px4.interface: external_mode
  std::unique_ptr<uav_nav_core::MapSubscription> map_sub_;
  std::unique_ptr<uav_nav_core::DynamicObstacleSubscription> obstacles_sub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp_lifecycle::LifecyclePublisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp_lifecycle::LifecyclePublisher<State>::SharedPtr state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
  rclcpp::Service<uav_nav_msgs::srv::GetReplanStart>::SharedPtr replan_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_, takeoff_srv_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reset_client_;
  rclcpp::TimerBase::SharedPtr control_timer_, block_timer_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;
  std::optional<rclcpp::Time> last_odom_time_, last_status_time_, last_map_time_;

  // ---- path follower plugin ----
  pluginlib::ClassLoader<uav_nav_core::PathFollower> follower_loader_{
    "uav_nav_core", "uav_nav_core::PathFollower"};
  uav_nav_core::PathFollower::Ptr follower_;

  // ---- map ----
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> map_;  // latest snapshot
  size_t blocks_by_moving_objects_{0};
  std::optional<double> unseen_s_;         // arc length of the first unseen part ahead, if any
  size_t ticks_following_{0}, ticks_unseen_limited_{0};  // diagnostics: how often it slowed
  Eigen::Vector3d dodge_offset_{Eigen::Vector3d::Zero()};    // [m] added to the position sent
  Eigen::Vector3d dodge_target_{Eigen::Vector3d::Zero()};    // [m] where the dodge is going
  Eigen::Vector3d dodge_velocity_{Eigen::Vector3d::Zero()};  // [m/s] of the offset, last tick
  std::optional<rclcpp::Time> last_threat_;
  size_t dodges_{0};
  // safety_filter.*: what it moved the vehicle off its path by (added to the position sent,
  // like the dodge's), and how often it acted.
  bool safety_enabled_{true}, safety_static_{true};
  double safety_margin_{0.2}, safety_return_rate_{0.5}, safety_max_offset_{3.0};
  SafetyFilterSettings safety_;
  Eigen::Vector3d safety_offset_{Eigen::Vector3d::Zero()};
  bool safety_was_active_{false};
  size_t safety_episodes_{0}, safety_ticks_{0}, safety_infeasible_ticks_{0};
  double tick_dt_{0.0};
  size_t escapes_{0};

  // ---- vehicle state ----
  uint8_t state_{State::WAIT_FOR_ODOM};
  bool odom_received_{false}, status_received_{false};
  Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
  double yaw_{0.0};
  uint8_t nav_state_{0}, arming_state_{0};
  VehicleHealth health_;
  CommandRetry commands_;
  std::optional<std::string> not_ready_;     // why the vehicle should not take off now
  std::optional<std::string> last_takeover_;  // why PX4 or the pilot last took over
  uint16_t last_takeover_code_{0};            // FollowPath FAILSAFE or PILOT_OVERRIDE
  std::vector<std::string> normal_flags_;     // failsafe flags set before the flight
  std::optional<rclcpp::Time> failsafe_report_deadline_;  // PX4 took over, reason pending
  Eigen::Vector3d hold_position_{Eigen::Vector3d::Zero()};
  double hold_yaw_{0.0};
  int offboard_counter_{0};
  bool pilot_override_{false};
  // ~/land: PX4's Land mode was asked for (LANDING), and after it the vehicle stays on the
  // ground (no automatic arming) until ~/takeoff.
  bool on_ground_hold_{false};
  std::optional<rclcpp::Time> land_requested_at_;
  std::optional<Eigen::Vector3d> home_;  // where it first armed on the ground
  bool was_armed_{false};
  std::optional<rclcpp::Time> last_tick_, last_state_publish_;
  uint8_t last_published_state_{255};

  // ---- path following ----
  std::shared_ptr<GoalHandle> goal_;   // active follow_path goal
  bool goal_final_{true};              // its path ends at the navigation goal
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;  // null when not following
  uint64_t path_version_{0};           // bumped whenever path_ changes
  uav_nav_core::Reference ref_;        // setpoint along path_: arc length, speed, accel, yaw
  std::optional<double> brake_s_;      // stop the reference before this arc length
  bool blocked_{false};                // braking before a blocked section, replan needed
  double blocked_s_{0.0};              // arc length of the blocked point
  bool stop_and_hover_{false};         // goal canceled: brake along the path, then hover
  // Where the last get_replan_start answer lies on path_ (valid for that path_version_ only).
  std::optional<std::pair<uint64_t, double>> replan_from_;
  int feedback_counter_{0};
};

}  // namespace uav_controller_server

#endif  // UAV_CONTROLLER_SERVER__CONTROLLER_SERVER_HPP_
