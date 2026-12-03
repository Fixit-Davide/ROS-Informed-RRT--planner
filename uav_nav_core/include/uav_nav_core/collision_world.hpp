// Collision checks of an axis-aligned robot box against a snapshot of the occupancy map and
// the boxes of moving objects (uav_nav_core/dynamic_obstacles.hpp).
//
// Unseen space under an obstacle counts as occupied: when a column of the box has an
// occupied voxel above it, within overhang_reach, and every voxel from the box's top layer up
// to it is unseen, the box is not free. The lidar often maps only the top of an object (a
// person far off, one or two rings on their head and shoulders), which leaves a floating
// band of voxels with nothing known below it; a path under it would fly through the person.
// Once the lidar has seen through that space (a seen voxel in between), it is flyable. Only
// with a map that carries the seen layer.
#ifndef UAV_NAV_CORE__COLLISION_WORLD_HPP_
#define UAV_NAV_CORE__COLLISION_WORLD_HPP_

#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "uav_nav_core/arc_length_path.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"
#include "uav_nav_core/occupancy_map.hpp"

namespace uav_nav_core
{

class CollisionWorld
{
public:
  // `map` may be null or empty (no scan yet): every state is then considered free.
  // `obstacles` are extra occupied boxes in the map frame (moving objects, predicted ahead).
  // overhang_reach [m]: how far above the box an obstacle with only unseen space under it
  // blocks the box (0: off).
  CollisionWorld(
    std::shared_ptr<const OccupancySnapshot> map, const Eigen::Vector3d & box_size,
    std::vector<Eigen::AlignedBox3d> obstacles = {}, double overhang_reach = kOverhangReach);

  static constexpr double kOverhangReach = 2.0;  // [m]

  // Moving objects checked in time (MovingObjects): a position is checked against the boxes
  // they sweep while the vehicle may be there, |p - moving.origin| along its way.
  void setMoving(MovingObjects moving) {moving_ = std::move(moving);}
  const MovingObjects & moving() const {return moving_;}
  // The same world for a box of another size.
  CollisionWorld withBoxSize(const Eigen::Vector3d & box_size) const;

  bool hasMap() const
  {
    return (map_ && map_->size() > 0) || !obstacles_.empty() || !moving_.empty();
  }
  const std::shared_ptr<const OccupancySnapshot> & map() const {return map_;}
  const std::vector<Eigen::AlignedBox3d> & obstacles() const {return obstacles_;}
  // True if the box centred at `p` overlaps no occupied voxel, no obstacle box (touching
  // faces do not count), no moving object while the vehicle may be there, and no unseen
  // space under an obstacle (see above).
  bool isFree(const Eigen::Vector3d & p) const;
  // isFree for a point the vehicle reaches after flying `travelled` metres (the controller
  // knows it along its path; isFree takes the straight distance from moving().origin).
  bool isFreeAt(const Eigen::Vector3d & p, double travelled) const;
  // Free of the occupancy map and the fixed obstacle boxes only (not of moving objects).
  bool isStaticFree(const Eigen::Vector3d & p) const;
  // isFree, and every voxel the box covers has been seen by the lidar (false when the map
  // has no seen layer).
  bool isKnownFree(const Eigen::Vector3d & p) const;
  // The fraction of the voxels the box centred at `p` covers that have been seen by the
  // sensors. 1 when the map is null or has no seen layer: nothing is known about unseen
  // space then, so nothing is limited by it. 0 for an unusable position.
  double seenFraction(const Eigen::Vector3d & p) const;
  // An occupied voxel straight under the box centred at `p`, between z_floor and the box's
  // bottom: the box is over an obstacle (a wall it flies over).
  bool isAboveObstacle(const Eigen::Vector3d & p, double z_floor) const;
  // Distance from the box centred at `p` to the closest occupied voxel or obstacle box (0 if
  // overlapping).
  double clearance(const Eigen::Vector3d & p) const;
  Eigen::Vector3d boxSize() const {return 2.0 * half_;}
  // Discretised straight-line check between `a` and `b`.
  bool isSegmentFree(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const;

private:
  // Voxel range [lo, hi] the box centred at p covers; false if p is unusable.
  bool voxelRange(const Eigen::Vector3d & p, Bonxai::CoordT & lo, Bonxai::CoordT & hi) const;
  // A column of the voxel box [lo, hi] has an occupied voxel above it, within
  // overhang_reach, with only unseen voxels from the box's top layer up to it.
  bool underUnseenOverhang(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const;

  // The box centred at `p` overlaps one of `boxes` (touching faces do not count).
  bool overlaps(const Eigen::Vector3d & p, const std::vector<Eigen::AlignedBox3d> & boxes) const;

  std::shared_ptr<const OccupancySnapshot> map_;
  Eigen::Vector3d half_;
  std::vector<Eigen::AlignedBox3d> obstacles_;
  MovingObjects moving_;
  double overhang_reach_;
};

// The first arc length in [s0, s1] (sampled every `step`) where less than min_fraction of
// the robot box has been seen, or nothing if the box is seen enough all along. The
// controller keeps its stop point before it, so the vehicle can always stop in space the
// sensors have seen: unknown space is not assumed free at speed.
std::optional<double> firstUnseen(
  const CollisionWorld & world, const ArcLengthPath & path, double s0, double s1, double step,
  double min_fraction);

// Line-of-sight shortcutting: from each kept point, straight to the farthest later point the
// box can fly to (isSegmentFree every `step`). Keeps the first and last point; a polyline
// that was free stays free and gets no longer.
std::vector<Eigen::Vector3d> shortcut(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline, double step);

// Corner rounding: every corner of the polyline (turn of at least min_turn [rad]) is replaced
// by a circular arc, tangent to both segments, sampled every `step` along it. The radius is
// the largest up to max_radius that the segments allow (half of each, all of the first and
// last) and whose chords the box can fly (isSegmentFree every check_step); it is halved until
// it fits, and a corner with no arc of at least min_radius that fits is kept as it is. The
// result is free wherever the input was, starts and ends at the same points, and is no
// longer. A follower that limits lateral acceleration can take the arcs at
// sqrt(max_lateral_accel * radius) instead of slowing for a sharp corner.
struct CornerRounding
{
  double max_radius{2.0};   // [m] 0: off
  double min_radius{0.3};   // [m]
  double step{0.2};         // [m] arc sampling
  double check_step{0.1};   // [m] collision check step along the chords
  double min_turn{0.05};    // [rad] smaller bends are kept as vertices
};
std::vector<Eigen::Vector3d> roundCorners(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline,
  const CornerRounding & options);

// The first point of the polyline (sampled every `step`) higher than above_z that is over an
// obstacle (isAboveObstacle down to z_floor) with less than min_fraction of the robot box
// seen, or nothing (also with min_fraction <= 0). A route over a wall whose top the sensors have not seen is blocked as soon as more
// of the wall is mapped: the planner flies over a wall only where it has seen over it.
std::optional<Eigen::Vector3d> firstUnseenOverObstacle(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline, double z_floor,
  double above_z, double step, double min_fraction);

// The shortest way out of a box that is not free at `p`: up or along one of the 8 horizontal
// directions (never down: the ground), to the first free position plus `margin` of free space
// beyond it, within max_distance and with z in [min_z, max_z]. The way may cross what the box
// is in, not anything behind it. Nothing if no such way (or `p` is free: nothing to do).
struct WayOut
{
  Eigen::Vector3d position;
  double distance;
  bool up;
};
std::optional<WayOut> findWayOut(
  const CollisionWorld & world, const Eigen::Vector3d & p, double max_distance, double margin,
  double min_z, double max_z, double step = 0.1);

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__COLLISION_WORLD_HPP_
