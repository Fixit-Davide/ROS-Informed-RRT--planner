// Planner server: serves the compute_path action with a global route plugin (A* by default)
// and a local path plugin (OMPL AIT* by default) along the first local.horizon metres of
// the route. The map arrives as zero-copy uav_nav_core::VoxelMap snapshots from the map server.
// Moving objects from the perception node (dynamic_obstacles.topic) are planned around where
// they will be while the vehicle may be at each point (dynamic_obstacles.timed, from the
// distance to the start: uav_nav_core::MovingObjects), or as boxes swept along their velocity
// over all of dynamic_obstacles.prediction_time (timed: false). A request can raise
// the top of the planning volume (ComputePath max_altitude, up to bounds.ceiling): after a
// recovery climbed, or for a goal set above bounds.max. The server raises it itself when the
// route below bounds.max is a long detour (route.raise_on_detour) and going over is cheaper.
// Every local path is moved off the obstacles it runs along (keep_clear: an elastic band over
// a distance field of the map, uav_nav_core::keepClear) before its corners are rounded.
#ifndef UAV_PLANNER_SERVER__PLANNER_SERVER_HPP_
#define UAV_PLANNER_SERVER__PLANNER_SERVER_HPP_

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/distance_field.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"
#include "uav_nav_core/global_planner.hpp"
#include "uav_nav_core/local_planner.hpp"
#include "uav_nav_core/voxel_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"
#include "uav_nav_msgs/action/compute_path.hpp"

namespace uav_planner_server
{

class PlannerServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using ComputePath = uav_nav_msgs::action::ComputePath;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ComputePath>;

  explicit PlannerServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PlannerServer() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  struct Plan
  {
    uint16_t error{ComputePath::Result::NONE};
    std::string error_msg;
    std::vector<Eigen::Vector3d> path, route;
    bool final{true};
    bool route_reused{false};
    double route_time{0.0}, local_time{0.0};
    size_t obstacles{0};
    bool raised{false};  // flown over a detour (route.raise_on_detour)
  };

  void mapCallback(std::shared_ptr<const uav_nav_core::VoxelMap> map);
  // The latest map with the moving objects as they are predicted now, for the planning box.
  // The map and the moving objects, timed from `start`.
  std::shared_ptr<const uav_nav_core::CollisionWorld> world(const Eigen::Vector3d & start) const;
  void worker();
  // Newest goal waiting, or the server is stopping: the running plan should give up.
  bool superseded() const;
  Plan plan(
    const Eigen::Vector3d & start, const Eigen::Vector3d & goal, double solve_time,
    const std::function<bool()> & cancelled, double top);
  // The last route, continued from `start`, if it is still usable: same goal, start within
  // route_reuse.max_deviation of it, and every segment still free in `world`. Else empty.
  std::vector<Eigen::Vector3d> reuseRoute(
    const uav_nav_core::CollisionWorld & world, const Eigen::Vector3d & start,
    const Eigen::Vector3d & goal) const;
  // The path handed out: kept off obstacles (keep_clear.*, inside `bounds`), corners rounded
  // (smoothing.*), then densified (waypoint_spacing).
  std::vector<Eigen::Vector3d> finish(
    const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & path,
    const uav_nav_core::Bounds & bounds) const;
  nav_msgs::msg::Path toPath(const std::vector<Eigen::Vector3d> & pts) const;
  // Length plus the global planner's climb / descent weights.
  double routeCost(const std::vector<Eigen::Vector3d> & route) const;
  // The part of `route` above `top` crosses over a wall whose top has not been seen
  // (route.over_seen_fraction); logs it and counts it.
  bool unseenOverWall(
    const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & route,
    double top);
  void publishMarkers(const std::vector<Eigen::Vector3d> & pts);
  void stopWorker();
  // Counts the outcome of a request for /diagnostics (worker thread).
  void recordOutcome(uint16_t error, const std::string & msg, const Plan & p);
  // /diagnostics: map age, plugins, plan outcomes and times.
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // parameters
  std::string map_frame_, map_topic_, map_updates_topic_, map_source_;
  uav_nav_core::Bounds bounds_;
  Eigen::Vector3d plan_box_;
  bool use_global_{true}, direct_if_visible_{true}, fallback_to_route_{true};
  double horizon_{10.0}, window_margin_{2.0}, waypoint_spacing_{1.0}, solve_time_{0.5};
  double check_resolution_{0.1};
  uav_nav_core::CornerRounding rounding_;  // smoothing.*
  uav_nav_core::KeepClearOptions keep_clear_;  // keep_clear.*
  double map_timeout_{3.0};  // [s] diagnostics: WARN when no map arrived for this long
  bool reuse_route_{true};
  double route_max_deviation_{2.0};  // [m] route_reuse.max_deviation
  double ceiling_{0.0};              // [m] bounds.ceiling: highest a request may raise the top
  std::string obstacles_topic_;      // dynamic_obstacles.topic (empty: off)
  double obstacles_timeout_{0.5}, prediction_time_{2.0}, obstacle_margin_{0.1};
  bool timed_obstacles_{true};       // dynamic_obstacles.timed
  uav_nav_core::Arrival arrival_;    // dynamic_obstacles.arrival.*
  double raise_on_detour_{1.5};      // route.raise_on_detour
  double over_seen_fraction_{0.6};   // route.over_seen_fraction
  double climb_weight_{0.0}, descent_weight_{0.0};  // of the global planner, for routeCost
  std::string global_type_, local_type_;

  // The loaders must outlive the plugins they created: declared first, destroyed last.
  std::unique_ptr<pluginlib::ClassLoader<uav_nav_core::GlobalPlanner>> global_loader_;
  std::unique_ptr<pluginlib::ClassLoader<uav_nav_core::LocalPlanner>> local_loader_;
  uav_nav_core::GlobalPlanner::Ptr global_;
  uav_nav_core::LocalPlanner::Ptr local_;

  std::unique_ptr<uav_nav_core::MapSubscription> map_sub_;
  std::unique_ptr<uav_nav_core::DynamicObstacleSubscription> obstacles_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr route_pub_, path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp_action::Server<ComputePath>::SharedPtr action_server_;

  mutable std::mutex world_mutex_;
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> last_snapshot_;
  bool warned_frame_{false};
  std::optional<rclcpp::Time> last_map_time_;  // executor thread only

  // Plan outcomes, written by the worker thread, read by the diagnostics.
  struct Stats
  {
    size_t succeeded{0}, failed{0}, canceled{0};
    size_t routes_planned{0}, routes_reused{0};
    size_t raised_top{0};          // requests planned above bounds.max z
    size_t raised_for_detour{0};   // routes flown over a detour
    size_t over_unseen{0};         // routes over a wall refused: its top not seen
    size_t last_obstacles{0};      // moving objects in the last plan
    uint16_t last_error{ComputePath::Result::NONE};
    std::string last_error_msg;
    double last_route_time{0.0}, last_local_time{0.0};
  };
  mutable std::mutex stats_mutex_;
  Stats stats_;
  std::atomic<bool> busy_{false};

  // The last route planned by the global planner and its goal (worker thread only).
  std::vector<Eigen::Vector3d> cached_route_;
  Eigen::Vector3d cached_goal_{Eigen::Vector3d::Constant(std::nan(""))};
  double cached_top_{0.0};  // top of the planning volume it was planned in
  bool cached_raised_{false};  // raised to the ceiling over a detour
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  mutable std::mutex goal_mutex_;
  std::condition_variable goal_cv_;
  std::shared_ptr<GoalHandle> pending_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
};

}  // namespace uav_planner_server

#endif  // UAV_PLANNER_SERVER__PLANNER_SERVER_HPP_
