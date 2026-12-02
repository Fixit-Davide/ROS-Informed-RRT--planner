// The distance field is the exact distance between grid cells and the nearest obstacle cell;
// the elastic band keeps paths off obstacles with it.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/distance_field.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/polyline.hpp"

using uav_nav_core::DistanceField;
using uav_nav_core::MapOptions;
using uav_nav_core::OccupancyMap;

TEST(DistanceField, MatchesTheNearestObstacleCell)
{
  // Random voxels of a 0.2 m map, a 0.4 m field: each cell's distance is that to the nearest
  // cell holding an occupied voxel centre (each centre counts in the cell nearest to it).
  OccupancyMap map(MapOptions{});
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> x(-6.0, 6.0), z(0.4, 3.6);
  std::vector<Eigen::Vector3d> pts;
  for (int i = 0; i < 60; ++i) {pts.emplace_back(x(rng), x(rng), z(rng));}
  for (int i = 0; i < 3; ++i) {map.insert(pts, {0.0, 0.0, 2.0});}
  const auto snap = map.snapshot();
  const Eigen::Vector3d lo(-4.0, -4.0, 0.4), hi(4.0, 4.0, 3.6);
  const double res = 0.4, cap = 2.0;
  const DistanceField field(snap.get(), {}, lo, hi, res, cap);
  ASSERT_FALSE(field.empty());
  // The obstacle cells, as the field sees them.
  std::vector<Eigen::Vector3d> cells;
  const Eigen::Vector3d origin = lo - Eigen::Vector3d::Constant(std::ceil(cap / res) * res);
  snap->forEachChunk([&](const uav_nav_core::OccupancyChunk & c) {
      for (const auto & p : c.centres) {
        cells.push_back(origin + ((p - origin) / res).array().round().matrix() * res);
      }
      return true;
    });
  ASSERT_FALSE(cells.empty());
  int checked = 0;
  for (double px = lo.x(); px <= hi.x() + 1e-9; px += res) {
    for (double py = lo.y(); py <= hi.y() + 1e-9; py += res) {
      for (double pz = lo.z(); pz <= hi.z() + 1e-9; pz += res) {
        const Eigen::Vector3d p(px, py, pz);
        double best = cap;
        for (const auto & c : cells) {best = std::min(best, (c - p).norm());}
        ASSERT_NEAR(field.distance(p), best, 1e-4) << p.transpose();
        ++checked;
      }
    }
  }
  EXPECT_GT(checked, 1000);
}

TEST(DistanceField, BoxesAndTheOutside)
{
  // A box occupying x in [1, 2]: 1 m from it at x = 0, capped far away.
  const DistanceField field(
    nullptr, {Eigen::AlignedBox3d(Eigen::Vector3d(1.0, -1.0, 0.0), Eigen::Vector3d(2.0, 1.0, 2.0))},
    Eigen::Vector3d(-4.0, -4.0, 0.0), Eigen::Vector3d(4.0, 4.0, 2.0), 0.5, 3.0);
  EXPECT_NEAR(field.distance({0.0, 0.0, 1.0}), 1.0, 1e-6);
  EXPECT_NEAR(field.distance({1.5, 0.0, 1.0}), 0.0, 1e-6);
  EXPECT_NEAR(field.distance({-4.0, 0.0, 1.0}), 3.0, 1e-6);  // 5 m: capped
  EXPECT_NEAR(field.distance({50.0, 0.0, 1.0}), 3.0, 1e-6);  // outside the grid
  // Nothing at all.
  const DistanceField none(nullptr, {}, Eigen::Vector3d::Zero(), Eigen::Vector3d::Ones(), 0.5, 2.0);
  EXPECT_NEAR(none.distance({0.5, 0.5, 0.5}), 2.0, 1e-9);
}

TEST(DistanceField, BuildsTheObstacleCourseVolumeQuickly)
{
  // A* bounds of the mixed_field tour (104 x 104 x 3.5 m) at the 0.4 m lattice.
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> pts;
  for (double y = -40.0; y <= 40.0; y += 0.1) {
    for (double zz = 0.4; zz <= 3.0; zz += 0.1) {pts.emplace_back(10.0, y, zz);}
  }
  map.insert(pts, {0.0, 0.0, 2.0});
  const auto snap = map.snapshot();
  const auto t0 = std::chrono::steady_clock::now();
  const DistanceField field(
    snap.get(), {}, Eigen::Vector3d(-52.0, -52.0, 0.5), Eigen::Vector3d(52.0, 52.0, 4.0), 0.4, 2.0);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("field over 104 x 104 x 3.5 m at 0.4 m: %.1f ms\n", ms);
  EXPECT_NEAR(field.distance({9.0, 0.0, 1.2}), 1.0, 0.25);
  EXPECT_LT(ms, 200.0);
}

namespace
{

// Walls along x from 2 to 8 m at the given y (thin, from the ground to 4.6 m).
std::shared_ptr<const uav_nav_core::OccupancySnapshot> walls(const std::vector<double> & ys)
{
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> pts;
  for (const double y : ys) {
    for (double x = 2.0; x <= 8.0; x += 0.05) {
      for (double z = 0.3; z <= 4.6; z += 0.05) {pts.emplace_back(x, y, z);}
    }
  }
  for (int i = 0; i < 3; ++i) {map.insert(pts, {5.0, -6.0, 2.0});}
  for (int i = 0; i < 3; ++i) {map.insert(pts, {5.0, 6.0, 2.0});}
  return map.snapshot();
}

double leastClearance(
  const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & path)
{
  double least = std::numeric_limits<double>::infinity();
  for (const auto & p : uav_nav_core::densify(path, 0.05)) {
    if (p.x() > 3.0 && p.x() < 7.0) {least = std::min(least, world.clearance(p));}
  }
  return least;
}

const Eigen::Vector3d kLo(-2.0, -6.0, 0.5), kHi(12.0, 6.0, 4.0);

}  // namespace

TEST(KeepClear, MovesAPathAlongAWallOutToTheDistance)
{
  // Straight along a wall whose face is 0.1 m off the 1.2 m planning box.
  const auto map = walls({-2.2});
  const uav_nav_core::CollisionWorld world(map, {1.2, 1.2, 0.9});
  const DistanceField field(map.get(), {}, kLo, kHi, 0.2, 1.0 + 0.6);
  const std::vector<Eigen::Vector3d> straight{{0.0, -3.0, 2.0}, {10.0, -3.0, 2.0}};
  ASSERT_TRUE(world.isSegmentFree(straight[0], straight[1], 0.05));
  const auto t0 = std::chrono::steady_clock::now();
  const auto path = uav_nav_core::keepClear(world, field, straight, kLo, kHi, {});
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const double before = leastClearance(world, straight), after = leastClearance(world, path);
  std::printf(
    "clearance %.2f -> %.2f m, length %.2f -> %.2f m, %zu points, %.1f ms\n", before, after,
    uav_nav_core::polylineLength(straight), uav_nav_core::polylineLength(path), path.size(), ms);
  EXPECT_LT(before, 0.2);
  EXPECT_GT(after, 0.6);  // smoothing pulls back a little
  EXPECT_LT(uav_nav_core::polylineLength(path), 10.8);
  EXPECT_TRUE(path.front().isApprox(straight.front()));
  EXPECT_TRUE(path.back().isApprox(straight.back()));
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_TRUE(world.isSegmentFree(path[i - 1], path[i], 0.05));
    EXPECT_NEAR(path[i].z(), 2.0, 0.05);  // pushed aside, not up or down: the wall is beside it
  }
}

TEST(KeepClear, StaysInTheMiddleOfANarrowPassage)
{
  // A 2.4 m corridor (1.2 m wider than the box): flown 0.15 m off its middle, the path ends
  // up about in the middle, where both walls push alike.
  const auto map = walls({-1.2, 1.2});
  const uav_nav_core::CollisionWorld world(map, {1.2, 1.2, 0.9});
  const DistanceField field(map.get(), {}, kLo, kHi, 0.2, 1.0 + 0.6);
  const std::vector<Eigen::Vector3d> off{{0.0, -0.15, 2.0}, {10.0, -0.15, 2.0}};
  const auto path = uav_nav_core::keepClear(world, field, off, kLo, kHi, {});
  double worst = 0.0;
  for (const auto & p : uav_nav_core::densify(path, 0.05)) {
    if (p.x() > 3.5 && p.x() < 6.5) {worst = std::max(worst, std::abs(p.y()));}
  }
  std::printf("off the corridor's middle: 0.15 -> %.2f m\n", worst);
  EXPECT_LT(worst, 0.12);
  for (size_t i = 1; i < path.size(); ++i) {
    EXPECT_TRUE(world.isSegmentFree(path[i - 1], path[i], 0.05));
  }
}
