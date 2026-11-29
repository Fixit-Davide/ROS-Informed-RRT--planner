// Geometry of the recovery behaviours, without ROS: how far the vehicle can climb, and the
// way back along where it came from.
#ifndef UAV_BEHAVIOR_SERVER__BEHAVIORS_HPP_
#define UAV_BEHAVIOR_SERVER__BEHAVIORS_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include "uav_nav_core/collision_world.hpp"

namespace uav_behavior_server
{

// Highest altitude, up to z_max, the vehicle box can rise to straight up from p: every box
// on the way, every `step`, must be free (and, with require_seen, seen by the lidar). Returns
// p.z() when it cannot rise at all.
double climbAltitude(
  const uav_nav_core::CollisionWorld & world, const Eigen::Vector3d & p, double z_max,
  double step, bool require_seen);

// The way back from `position` along `history` (positions flown, oldest first), at most
// `distance` long: from the history point closest to `position` backwards in time. It ends
// `step` before the first point that is not free any more. Empty if there is no way back.
std::vector<Eigen::Vector3d> backUpPath(
  const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & history,
  const Eigen::Vector3d & position, double distance, double step);

// Positions flown, spaced at least `spacing` apart, at most `max_length` of them in total
// length (the oldest are dropped).
class Trail
{
public:
  Trail(double spacing, double max_length) : spacing_(spacing), max_length_(max_length) {}
  void add(const Eigen::Vector3d & p);
  // Drops every point after the one closest to p (the vehicle flew back to there).
  void truncateAt(const Eigen::Vector3d & p);
  void clear() {points_.clear();}
  const std::vector<Eigen::Vector3d> & points() const {return points_;}
  double length() const;

private:
  double spacing_, max_length_;
  std::vector<Eigen::Vector3d> points_;
};

}  // namespace uav_behavior_server

#endif  // UAV_BEHAVIOR_SERVER__BEHAVIORS_HPP_
