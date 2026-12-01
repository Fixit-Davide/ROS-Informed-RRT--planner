// Behavior server: the recovery behaviours the navigator's tree runs when planning fails, as
// actions (like Nav2's behavior_server):
//  - climb:   rise straight up through space that is free (and seen), hover, look around;
//  - back_up: fly back along the way the vehicle came;
//  - wait:    hover until no moving object is near, or for a while.
// It never talks to PX4: climb and back_up send their path to the controller server's
// follow_path action, which keeps its block checks, braking and cancel behaviour, so the
// controller stays the only node that commands the vehicle. One behaviour runs at a time: a
// new request preempts the running one.
#ifndef UAV_BEHAVIOR_SERVER__BEHAVIOR_SERVER_HPP_
#define UAV_BEHAVIOR_SERVER__BEHAVIOR_SERVER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "uav_behavior_server/behaviors.hpp"
#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"
#include "uav_nav_core/voxel_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"
#include "uav_nav_msgs/action/back_up.hpp"
#include "uav_nav_msgs/action/climb.hpp"
#include "uav_nav_msgs/action/follow_path.hpp"
#include "uav_nav_msgs/action/wait.hpp"
#include "uav_nav_msgs/msg/controller_state.hpp"

namespace uav_behavior_server
{

class BehaviorServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using Climb = uav_nav_msgs::action::Climb;
  using BackUp = uav_nav_msgs::action::BackUp;
  using Wait = uav_nav_msgs::action::Wait;
  using FollowPath = uav_nav_msgs::action::FollowPath;
  using ControllerState = uav_nav_msgs::msg::ControllerState;

  explicit BehaviorServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~BehaviorServer() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  enum class Kind { NONE, CLIMB, BACK_UP, WAIT };
  enum class Phase { WAIT_HOVER, FOLLOW, DWELL, WAITING };
  // The behaviour that runs (all on this node's executor thread).
  struct Job
  {
    Kind kind{Kind::NONE};
    Phase phase{Phase::WAIT_HOVER};
    rclcpp::Time started{0, 0, RCL_ROS_TIME}, phase_started{0, 0, RCL_ROS_TIME};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};  // where it started (hold position)
    double path_length{0.0};
    std::shared_ptr<rclcpp_action::ServerGoalHandle<Climb>> climb;
    std::shared_ptr<rclcpp_action::ServerGoalHandle<BackUp>> back_up;
    std::shared_ptr<rclcpp_action::ServerGoalHandle<Wait>> wait;
    rclcpp_action::ClientGoalHandle<FollowPath>::SharedPtr follow;
    std::optional<rclcpp_action::ClientGoalHandle<FollowPath>::WrappedResult> follow_result;
    std::optional<std::string> follow_error;
    uint64_t seq{0};
    bool cleared{false};  // wait: ended because nothing moving was near
    std::optional<rclcpp::Time> blocked_since;  // the controller reports its path blocked
  };

  template<typename ActionT>
  typename rclcpp_action::Server<ActionT>::SharedPtr makeServer(
    const std::string & name, Kind kind,
    std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> Job::* slot);
  void tick();
  void tickClimb(const rclcpp::Time & t);
  void tickBackUp(const rclcpp::Time & t);
  void tickWait(const rclcpp::Time & t);
  // Hands `path` to the controller (follow_path, final), for the running job.
  bool sendPath(const std::vector<Eigen::Vector3d> & path);
  void cancelFollow();
  // The job's path has been reported blocked for blocked_timeout: stop it and fail the job.
  bool blockedTooLong(const rclcpp::Time & t);
  // Ends the running job: succeeded, canceled (the client asked) or aborted.
  void finish(uint16_t code, const std::string & msg);
  bool hovering() const;
  bool airborne() const;
  std::shared_ptr<const uav_nav_core::CollisionWorld> world(const rclcpp::Time & t) const;
  // Moving objects within `radius` of the vehicle now.
  size_t obstaclesNear(const rclcpp::Time & t, double radius) const;
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);
  static const char * kindName(Kind k);

  // parameters
  std::string map_frame_, state_topic_, map_topic_, map_updates_topic_, map_source_;
  std::string follow_action_, obstacles_topic_;
  Eigen::Vector3d robot_size_{0.9, 0.9, 0.6};
  double ceiling_{4.0}, rate_hz_{10.0}, hover_timeout_{5.0}, blocked_timeout_{3.0};
  double climb_step_{0.1}, climb_min_height_{0.3};
  bool climb_require_seen_{true};
  double back_up_min_distance_{0.5}, back_up_step_{0.1};
  double obstacles_timeout_{0.5}, obstacle_margin_{0.1};

  // ROS interfaces
  rclcpp_action::Server<Climb>::SharedPtr climb_server_;
  rclcpp_action::Server<BackUp>::SharedPtr back_up_server_;
  rclcpp_action::Server<Wait>::SharedPtr wait_server_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp::Subscription<ControllerState>::SharedPtr state_sub_;
  std::unique_ptr<uav_nav_core::MapSubscription> map_sub_;
  std::unique_ptr<uav_nav_core::DynamicObstacleSubscription> obstacles_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  // state
  std::optional<ControllerState> controller_;
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> map_;
  std::unique_ptr<Trail> trail_;
  bool recording_{true};  // off while backing up
  std::optional<Job> job_;
  uint64_t seq_{0};
  size_t runs_[4]{0, 0, 0, 0}, succeeded_[4]{0, 0, 0, 0};
  std::string last_outcome_;
};

}  // namespace uav_behavior_server

#endif  // UAV_BEHAVIOR_SERVER__BEHAVIOR_SERVER_HPP_
