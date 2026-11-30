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
