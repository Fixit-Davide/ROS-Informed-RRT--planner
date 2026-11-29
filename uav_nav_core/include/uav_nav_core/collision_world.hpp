// Collision checks of an axis-aligned robot box against a snapshot of the occupancy map and
// the boxes of moving objects (uav_nav_core/dynamic_obstacles.hpp).
#ifndef UAV_NAV_CORE__COLLISION_WORLD_HPP_
#define UAV_NAV_CORE__COLLISION_WORLD_HPP_

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "uav_nav_core/occupancy_map.hpp"

namespace uav_nav_core
{

class CollisionWorld
{
public:
  // `map` may be null or empty (no scan yet): every state is then considered free.
  // `obstacles` are extra occupied boxes in the map frame (moving objects, predicted ahead).
  CollisionWorld(
    std::shared_ptr<const OccupancySnapshot> map, const Eigen::Vector3d & box_size,
    std::vector<Eigen::AlignedBox3d> obstacles = {});

  bool hasMap() const {return (map_ && map_->size() > 0) || !obstacles_.empty();}
  const std::shared_ptr<const OccupancySnapshot> & map() const {return map_;}
  const std::vector<Eigen::AlignedBox3d> & obstacles() const {return obstacles_;}
  // True if the box centred at `p` overlaps no occupied voxel and no obstacle box (touching
  // faces do not count).
  bool isFree(const Eigen::Vector3d & p) const;
  // isFree, and every voxel the box covers has been seen by the lidar (false when the map
  // has no seen layer).
  bool isKnownFree(const Eigen::Vector3d & p) const;
  // Distance from the box centred at `p` to the closest occupied voxel or obstacle box (0 if
  // overlapping).
  double clearance(const Eigen::Vector3d & p) const;
  Eigen::Vector3d boxSize() const {return 2.0 * half_;}
  // Discretised straight-line check between `a` and `b`.
  bool isSegmentFree(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const;

private:
  // Voxel range [lo, hi] the box centred at p covers; false if p is unusable.
  bool voxelRange(const Eigen::Vector3d & p, Bonxai::CoordT & lo, Bonxai::CoordT & hi) const;

  std::shared_ptr<const OccupancySnapshot> map_;
  Eigen::Vector3d half_;
  std::vector<Eigen::AlignedBox3d> obstacles_;
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__COLLISION_WORLD_HPP_
