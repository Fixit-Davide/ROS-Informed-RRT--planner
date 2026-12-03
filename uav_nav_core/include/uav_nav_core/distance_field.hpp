// Distance to the nearest obstacle over a box of space: a regular grid holding, for each cell
// centre, the Euclidean distance to the nearest occupied voxel (or fixed obstacle box) of a
// map snapshot, exact on the grid (Felzenszwalb and Huttenlocher's distance transform, one
// pass per axis) and capped at max_distance. Obstacles up to max_distance outside the box
// count too. Built once per plan, read in O(1): the planners' cost for flying close to walls.
#ifndef UAV_NAV_CORE__DISTANCE_FIELD_HPP_
#define UAV_NAV_CORE__DISTANCE_FIELD_HPP_

#include <array>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/occupancy_map.hpp"

namespace uav_nav_core
{

class DistanceField
{
public:
  DistanceField() = default;
  // Cell centres at min + i * resolution, up to max. `map` may be null (nothing occupied).
  // Each obstacle box occupies the cells whose centres it covers.
  DistanceField(
    const OccupancySnapshot * map, const std::vector<Eigen::AlignedBox3d> & boxes,
    const Eigen::Vector3d & min, const Eigen::Vector3d & max, double resolution,
    double max_distance);

  bool empty() const {return d_.empty();}
  double resolution() const {return res_;}
  double maxDistance() const {return max_distance_;}
  // [m] from the cell centre nearest to p to the nearest obstacle's centre (voxel or box
  // cell), at most max_distance; max_distance outside the grid.
  double distance(const Eigen::Vector3d & p) const;
  // The direction the distance grows fastest at p (central differences one cell apart), unit
  // length, or zero where it is flat (nothing within max_distance, or midway between two
  // obstacles).
  Eigen::Vector3d gradient(const Eigen::Vector3d & p) const;

private:
  int32_t index(const Eigen::Vector3i & c) const {return (c.z() * n_[1] + c.y()) * n_[0] + c.x();}

  Eigen::Vector3d min_{Eigen::Vector3d::Zero()};  // of the padded grid
  double res_{1.0};
  double max_distance_{0.0};
  int pad_{0};                      // cells added on each side for obstacles just outside
  std::array<int, 3> n_{0, 0, 0};   // padded grid size
  std::vector<float> d_;            // [m]
};

// The planners' cost for flying close to obstacles: (1 - c / distance)^2 where the robot box
// clears the nearest obstacle by c < distance (c: the field's distance less half the box's
// width), 0 beyond. Inactive without a field or with distance <= 0.
struct ClearancePenalty
{
  const DistanceField * field{nullptr};
  double distance{1.0};    // [m]
  double half_width{0.0};  // [m] of the robot box

  bool active() const {return field && !field->empty() && distance > 0.0;}
  double at(const Eigen::Vector3d & p) const;
  // Mean over points every `step` along a -> b, b included and a not (a chain of segments
  // counts each point once).
  double mean(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const;
  // Highest at points every `step` along a -> b, both ends included.
  double worst(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const;
};

// An elastic band that keeps a path off obstacles: the path, cut into points every
// `spacing`, is relaxed `iterations` times. Each inner point moves away from the nearest
// obstacle (along the field's gradient, by step * (1 - c / distance) while its box clears it
// by c < distance) and towards the middle of its neighbours (smoothing * the offset), only to
// where it and both its segments stay free (world.isFree, isSegmentFree every check_step)
// and inside [min, max]. Then points the path can do without are dropped (the cut stays
// within `tolerance` of them and is free). The ends never move: a path that was free stays
// free. A search or a straight line runs along a wall at whatever clearance the planning box
// leaves; this moves it out to about `distance` where there is room, and leaves it in the
// middle of a passage narrower than that.
struct KeepClearOptions
{
  double distance{1.0};      // [m] box clearance beyond which nothing pushes; 0: off
  double spacing{0.3};       // [m]
  int iterations{30};
  double step{0.1};          // [m] largest push per iteration
  double smoothing{0.3};     // towards the neighbours' middle, per iteration
  double check_step{0.1};    // [m]
  double tolerance{0.05};    // [m] of dropping points
};
std::vector<Eigen::Vector3d> keepClear(
  const CollisionWorld & world, const DistanceField & field,
  const std::vector<Eigen::Vector3d> & path, const Eigen::Vector3d & min,
  const Eigen::Vector3d & max, const KeepClearOptions & options);

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__DISTANCE_FIELD_HPP_
