// Plugin interface of the controller server's path follower (the role of nav2_core::Controller).
//
// The controller server owns the path and everything measured along it: where the reference
// is (Reference::s), where it must stop (braking before a blocked section, a cancel), how new
// segments are spliced on, the action feedback. Each control tick it asks the follower to move
// the reference on and to turn it into a PX4 setpoint. That split keeps the server's splicing,
// block checks and replan starts working for any follower: the current jerk-limited speed
// profile, an MPC or a trajectory optimiser.
#ifndef UAV_NAV_CORE__PATH_FOLLOWER_HPP_
#define UAV_NAV_CORE__PATH_FOLLOWER_HPP_

#include <memory>
#include <vector>
#include <string>

#include <Eigen/Core>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "uav_nav_core/arc_length_path.hpp"

namespace uav_nav_core
{

// Where the setpoint is along the path, and how it moves there.
struct Reference
{
  double s{0.0};    // arc length [m]
  double v{0.0};    // speed along the path [m/s]
  double a{0.0};    // acceleration along the path [m/s^2]
  double yaw{0.0};  // heading [rad], in the map frame
};

// What the controller server sends PX4, in the map frame (it converts to NED).
struct Setpoint
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};      // feed-forward
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};  // feed-forward
  double yaw{0.0};
};

class PathFollower
{
public:
  using Ptr = std::shared_ptr<PathFollower>;
  virtual ~PathFollower() = default;

  // Declare and read the parameters, which live under "<name>." on the server node. A
  // follower may change them at runtime (parameter callbacks): all calls, the parameter
  // callbacks included, come from the server's executor thread.
  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) = 0;
  virtual void activate() {}
  virtual void deactivate() {}
  virtual void cleanup() {}

  // The server starts following `path` (never empty). The reference it passes to update()
  // starts at s = 0 with the speed, acceleration and yaw the vehicle already has, so a
  // spliced path continues without a jump.
  virtual void setPath(const std::shared_ptr<const ArcLengthPath> & path) = 0;

  // Highest speed [m/s] at each vertex of the current path (one per vertex, set after
  // setPath: the server's clearance limit), on top of the follower's own limits. Empty: none.
  // A follower without a speed profile may ignore it.
  virtual void setSpeedCaps(const std::vector<double> & /*caps*/) {}

  // Moves `ref` along the current path for dt [s] and returns the setpoint for it. The
  // reference must not pass s_stop (end of the path, or the braking point) and should reach
  // it at rest. vehicle_position is the measured position, for followers that wait for a
  // vehicle that lags behind.
  virtual Setpoint update(
    Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position, double dt) = 0;

  // Arc length the reference needs to come to rest from `ref`: where the server places the
  // stop point when a path is canceled.
  virtual double stoppingDistance(const Reference & ref) const = 0;
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__PATH_FOLLOWER_HPP_
