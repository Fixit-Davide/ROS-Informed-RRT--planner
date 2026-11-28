// Map server side (deltas -> VoxelMapUpdate) against the assembler on the receiving side.
#include <gtest/gtest.h>

#include <random>
#include <set>
#include <tuple>
#include <vector>

#include "uav_nav_core/voxel_map_update.hpp"

using uav_nav_core::MapDelta;
using uav_nav_core::MapOptions;
using uav_nav_core::OccupancyMap;
using uav_nav_core::VoxelMapAssembler;
using uav_nav_msgs::msg::VoxelMapUpdate;

namespace
{

std::set<std::tuple<int, int, int>> toSet(const std::vector<Bonxai::CoordT> & v)
{
  std::set<std::tuple<int, int, int>> s;
  for (const auto & c : v) {s.emplace(c.x, c.y, c.z);}
  return s;
}

std::vector<Eigen::Vector3d> scan(std::mt19937 & rng, const Eigen::Vector3d & o)
{
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::vector<Eigen::Vector3d> pts;
  for (int b = 0; b < 5; ++b) {
    const Eigen::Vector3d c = o + Eigen::Vector3d(7.0 * u(rng), 7.0 * u(rng), 1.0 * u(rng));
    for (int i = 0; i < 200; ++i) {pts.push_back(c + 0.5 * Eigen::Vector3d(u(rng), u(rng), u(rng)));}
  }
  return pts;
}

struct Source
{
  OccupancyMap map{[]() {MapOptions o; o.min_z = -100.0; o.max_z = 100.0; return o;}()};
  uint64_t sequence{0};
  std::mt19937 rng{5};

  VoxelMapUpdate next(bool keyframe = false)
  {
    const Eigen::Vector3d o(0.1 * sequence, 0.0, 2.0);
    map.insert(scan(rng, o), o);
    MapDelta d;
    const auto snap = map.snapshot(&d);
    VoxelMapUpdate m;
    m.header.frame_id = "map";
    m.resolution = 0.2;
    m.sequence = ++sequence;
    m.keyframe = keyframe;
    if (keyframe) {
      uav_nav_core::toCells(snap->voxels(), m.added);
    } else {
      uav_nav_core::toCells(d.added, m.added);
      uav_nav_core::toCells(d.removed, m.removed);
    }
    return m;
  }
};

}  // namespace

TEST(VoxelMapAssembler, RebuildsTheMapFromKeyframeAndChanges)
{
  Source src;
  VoxelMapAssembler asm_;
  EXPECT_EQ(asm_.apply(src.next()), nullptr);  // no keyframe yet
  ASSERT_NE(asm_.apply(src.next(true)), nullptr);
  size_t delta_cells = 0, full_cells = 0;
  for (int i = 0; i < 30; ++i) {
    const auto m = src.next();
    delta_cells += (m.added.size() + m.removed.size()) / 3;
    const auto map = asm_.apply(m);
    ASSERT_NE(map, nullptr);
    full_cells += map->snapshot->size();
    ASSERT_EQ(toSet(map->snapshot->voxels()), toSet(src.map.snapshot()->voxels())) << i;
  }
  // The point of it: changes are a fraction of the map.
  EXPECT_LT(delta_cells, full_cells / 3);
}

TEST(VoxelMapAssembler, WaitsForAKeyframeAfterAMissedUpdate)
{
  Source src;
  VoxelMapAssembler asm_;
  ASSERT_NE(asm_.apply(src.next(true)), nullptr);
  ASSERT_NE(asm_.apply(src.next()), nullptr);
  src.next();  // lost
  EXPECT_EQ(asm_.apply(src.next()), nullptr);
  EXPECT_FALSE(asm_.synced());
  EXPECT_EQ(asm_.missed(), 1u);
  EXPECT_EQ(asm_.apply(src.next()), nullptr);
  const auto map = asm_.apply(src.next(true));
  ASSERT_NE(map, nullptr);
  EXPECT_EQ(toSet(map->snapshot->voxels()), toSet(src.map.snapshot()->voxels()));
  ASSERT_NE(asm_.apply(src.next()), nullptr);
}
