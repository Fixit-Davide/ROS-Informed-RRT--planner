// Moving objects from the perception node (uav_nav_msgs/DynamicObstacleArray) as collision
// boxes: each object's box swept along its velocity over a prediction horizon, so a path that
// crosses where the object will be in the next seconds counts as blocked. The boxes reach
// down to the ground: the lidar often sees only part of a person (one or two rings from
// afar), and a box floating where that part was let the planner route under the person.
// Only objects the perception has seen flying, with the space under them seen empty
// (DynamicObstacle::floating), keep their own height: the drone may pass under them.
#ifndef UAV_NAV_CORE__DYNAMIC_OBSTACLES_HPP_
#define UAV_NAV_CORE__DYNAMIC_OBSTACLES_HPP_

#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <uav_nav_msgs/msg/dynamic_obstacle_array.hpp>

namespace uav_nav_core
{

struct DynamicObstacle
{
  uint32_t id{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  // box centre [m]
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};  // [m/s]
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};      // box edges [m]
  bool floating{false};  // the space under it was seen empty: not taken down to the ground
};

std::vector<DynamicObstacle> fromMsg(const uav_nav_msgs::msg::DynamicObstacleArray & msg);

// The box each obstacle covers between `from` and `from + horizon` seconds after the
// observation (constant velocity), grown by `margin` per side, and down to ground_z when its
// bottom is above it, unless it is floating.
std::vector<Eigen::AlignedBox3d> sweptBoxes(
  const std::vector<DynamicObstacle> & obstacles, double from, double horizon, double margin,
  double ground_z = -std::numeric_limits<double>::infinity());

// When the vehicle can be at a point `d` metres along its way: not before d / fast_speed (the
// fastest it flies) and not after d / slow_speed, each widened by `slack` (timing errors: the
// plan's latency, the follower's lag, accelerating from rest).
struct Arrival
{
  double fast_speed{1.5};   // [m/s]
  double slow_speed{0.75};  // [m/s]
  double slack{0.5};        // [s]
  // [earliest, latest] [s], earliest >= 0.
  std::pair<double, double> window(double d) const;
};

// Moving objects checked in time. A box swept over the whole prediction horizon blocks every
// point the object will cross in the next seconds, however long the vehicle takes to get
// there: a ball crossing the path 6 m ahead blocked it although it was gone 3 s before the
// vehicle arrived, and a start inside the swept box left the planner no route at all. Here a
// point `d` metres along the way meets only the boxes the objects sweep while the vehicle may
// be there (arrival.window(d)), cut to [0, horizon]: a point the vehicle cannot reach within
// the horizon is not blocked by them (it is checked again as the vehicle comes closer).
struct MovingObjects
{
  std::vector<DynamicObstacle> objects;
  double age{0.0};          // [s] since the observation, at t = 0
  Arrival arrival;
  double horizon{2.0};      // [s] predicted no further than this
  double margin{0.1};       // [m] per side
  double ground_z{-std::numeric_limits<double>::infinity()};  // see sweptBoxes
  // Where the way starts: a check by position alone takes d = |p - origin| (the shortest way
  // there, so the earliest arrival is never too late).
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};

  bool empty() const {return objects.empty();}
  // The boxes for a point `d` metres along the way (empty when it is out of the horizon).
  std::vector<Eigen::AlignedBox3d> boxesAt(double d) const;
  // Leaves out the objects whose boxes at the start (d = 0: while the vehicle is still
  // there) overlap the vehicle's box of `box_size` centred at `p`. No way leads out of an
  // object the vehicle starts in, so a plan around it fails at once (no route at all); the
  // controller's dodge and safety filter keep clear of it. Returns how many were left out.
  size_t dropCovering(const Eigen::Vector3d & p, const Eigen::Vector3d & box_size);
};

// The latest DynamicObstacleArray of a topic, readable from any thread.
class DynamicObstacleSubscription
{
public:
  // An empty topic subscribes to nothing: there are never any obstacles.
  DynamicObstacleSubscription(rclcpp_lifecycle::LifecycleNode & node, const std::string & topic);

  bool enabled() const {return static_cast<bool>(sub_);}
  const std::string & topic() const {return topic_;}
  // Obstacles of the latest message, if it is at most `timeout` [s] old at `now`; `age`
  // gets how old it is.
  std::vector<DynamicObstacle> latest(
    const rclcpp::Time & now, double timeout, double * age = nullptr) const;
  // Their boxes swept from now to now + horizon (sweptBoxes from the message's age), down
  // to the ground level.
  std::vector<Eigen::AlignedBox3d> boxes(
    const rclcpp::Time & now, double timeout, double horizon, double margin) const;
  // The same objects checked in time (MovingObjects), from where the way starts.
  MovingObjects moving(
    const rclcpp::Time & now, double timeout, double horizon, double margin,
    const Arrival & arrival, const Eigen::Vector3d & origin = Eigen::Vector3d::Zero()) const;
  size_t received() const;
  // [m] in the message frame (default 0: the map frame's ground); -inf keeps boxes as seen.
  void setGroundLevel(double z) {ground_z_ = z;}

private:
  std::string topic_;
  rclcpp::Subscription<uav_nav_msgs::msg::DynamicObstacleArray>::SharedPtr sub_;
  mutable std::mutex mutex_;
  std::vector<DynamicObstacle> obstacles_;
  double ground_z_{0.0};
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  bool have_{false};
  size_t received_{0};
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__DYNAMIC_OBSTACLES_HPP_
