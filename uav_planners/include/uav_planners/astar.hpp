// A* over a coarse 3D lattice of robot positions, checked against a CollisionWorld, followed
// by line-of-sight shortcutting. The route is only a guide for the local planner, which plans
// the flyable path along it. No ROS here: AStarPlanner wraps it as a planner server plugin.
#ifndef UAV_PLANNERS__ASTAR_HPP_
#define UAV_PLANNERS__ASTAR_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/distance_field.hpp"

namespace uav_planners
{

using uav_nav_core::CollisionWorld;

struct AStarOptions
{
  double resolution{0.4};         // [m] lattice spacing; keep it <= the smallest box size
  double snap_radius{1.2};        // [m] how far an invalid start / goal may be moved
  double snap_down_weight{2.0};   // moving it down counts this many times as far
  double shortcut_step{0.1};      // [m] sampling step of the line-of-sight checks
  size_t max_expansions{500000};  // give up after expanding this many nodes
  // Extra cost per metre climbed / descended, on top of the length: with climb_weight 1, a
  // metre up costs as much as two metres level, so going around is preferred to going over
  // when it is less than that much longer. 0: length only.
  double climb_weight{0.0};
  double descent_weight{0.0};
  // Extra cost for space the sensors have not seen: a move into a node whose robot box is
  // seen to fraction f costs (1 + unseen_weight * (1 - f)) times as much. Unseen space is
  // free for the planner, so without it a route cuts through the unmapped side of a wall as
  // readily as through mapped corridors, and is blocked again as soon as that side is seen.
  // 0: off (also with a map without a seen layer).
  double unseen_weight{0.0};
  // Extra cost for flying close to obstacles: a move into a node whose robot box clears the
  // nearest occupied voxel by c < clearance_distance costs
  // (1 + clearance_weight * (1 - c / clearance_distance)^2) times as much. Without it the
  // route hugs every wall it passes (shortest), and each voxel newly mapped on that wall's face
  // blocks it again. The clearance comes from a distance field over the lattice around the
  // start and goal (clearance_window more on each side, within the bounds): a 0.4 m field of
  // the whole mixed_field volume takes ~50-90 ms. 0: off.
  double clearance_weight{0.0};
  double clearance_distance{1.0};  // [m]
  double clearance_window{8.0};    // [m]
};

struct AStarResult
{
  bool success{false};
  std::vector<Eigen::Vector3d> path;  // start, shortcut lattice nodes, goal
  double length{0.0};                 // [m]
  size_t expansions{0};
  double field_ms{0.0};               // [ms] building the distance field
};

class AStar
{
public:
  explicit AStar(const AStarOptions & options) : options_(options) {}

  // Route from start to goal inside [bounds_min, bounds_max]. Lattice nodes are positions of
  // the robot box; a node is usable when world.isFree() holds there. Moves go to the 26
  // neighbours without cutting corners, cost = Euclidean length + climb_weight * climb +
  // descent_weight * descent, heuristic = the same cost of the straight line to the goal
  // (admissible; unseen_weight and clearance_weight only add cost). Shortcuts are checked with isSegmentFree()
  // every shortcut_step; they never cost more than the lattice path they replace (the cost is
  // a norm, and with unseen_weight a shortcut through less seen space is only taken when its
  // cost, sampled along it, is not higher; with clearance_weight, also only when it passes no
  // closer to an obstacle than the lattice path it replaces).
  AStarResult plan(
    const CollisionWorld & world, const Eigen::Vector3d & bounds_min,
    const Eigen::Vector3d & bounds_max, const Eigen::Vector3d & start,
    const Eigen::Vector3d & goal) const;

  // Cost of the straight segment a -> b: length, climb and descent weights, and the unseen
  // and clearance weights on the mean unseen fraction and clearance penalty sampled every
  // lattice step along it (the clearance with `field`, when given).
  double segmentCost(
    const CollisionWorld & world, const Eigen::Vector3d & a, const Eigen::Vector3d & b,
    const uav_nav_core::DistanceField * field = nullptr) const;
  // The clearance penalty with `field` for the world's box (inactive without a field).
  uav_nav_core::ClearancePenalty clearancePenalty(
    const CollisionWorld & world, const uav_nav_core::DistanceField * field) const;

private:
  std::vector<Eigen::Vector3d> shortcutByCost(
    const CollisionWorld & world, const std::vector<Eigen::Vector3d> & chain,
    const uav_nav_core::DistanceField * field) const;

  AStarOptions options_;
};

}  // namespace uav_planners

#endif  // UAV_PLANNERS__ASTAR_HPP_
