#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/polyline.hpp"

using uav_nav_core::CollisionWorld;
using uav_nav_core::MapOptions;
using uav_nav_core::OccupancyMap;

namespace
{

const Eigen::Vector3d kOrigin(0.0, 0.0, 2.0);

// Wall perpendicular to x at `x`, as a lidar at kOrigin would see it.
std::vector<Eigen::Vector3d> wall(double x)
{
  std::vector<Eigen::Vector3d> pts;
  for (double y = -3.0; y <= 3.0; y += 0.05) {
    for (double z = 0.5; z <= 4.0; z += 0.05) {pts.emplace_back(x, y, z);}
  }
  return pts;
}

Bonxai::CoordT coordOf(const Eigen::Vector3d & p, double res)
{
  return {static_cast<int32_t>(std::floor(p.x() / res)),
    static_cast<int32_t>(std::floor(p.y() / res)),
    static_cast<int32_t>(std::floor(p.z() / res))};
}

}  // namespace

TEST(OccupancyMap, WallIsOccupiedAndRaysAreFree)
{
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  const auto snap = map.snapshot();
  ASSERT_GT(snap->size(), 0u);
  EXPECT_TRUE(snap->isOccupied(coordOf({5.05, 0.0, 2.0}, 0.2)));
  EXPECT_FALSE(snap->isOccupied(coordOf({2.5, 0.0, 2.0}, 0.2)));
  for (const auto & c : snap->voxels()) {EXPECT_EQ(c.x, 25);}  // only the wall column
}

TEST(OccupancyMap, PointsOutsideZLimitsAreDropped)
{
  MapOptions opt;
  opt.min_z = 0.3;
  opt.max_z = 6.0;
  OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> floor_and_sky{{3.0, 0.0, 0.1}, {3.0, 1.0, 0.29}, {3.0, 0.0, 7.0},
    {std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}};
  EXPECT_EQ(map.insert(floor_and_sky, kOrigin), 0u);
  EXPECT_EQ(map.snapshot()->size(), 0u);
}

TEST(OccupancyMap, RemovedObstacleIsClearedByLaterScans)
{
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  ASSERT_TRUE(map.snapshot()->isOccupied(coordOf({5.05, 0.0, 2.0}, 0.2)));
  // The wall moved back to x = 8: rays now cross x = 5 and lower its occupancy.
  for (int i = 0; i < 10; ++i) {map.insert(wall(8.05), kOrigin);}
  const auto snap = map.snapshot();
  EXPECT_FALSE(snap->isOccupied(coordOf({5.05, 0.0, 2.0}, 0.2)));
  EXPECT_TRUE(snap->isOccupied(coordOf({8.05, 0.0, 2.0}, 0.2)));
}

// The top of a door at x = 3 (z 1.6 to 2.6), as the lidar sees it up close: no rays below.
std::vector<Eigen::Vector3d> doorTop()
{
  std::vector<Eigen::Vector3d> pts;
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    for (double z = 1.6; z <= 2.6; z += 0.05) {pts.emplace_back(3.05, y, z);}
  }
  return pts;
}

// The wall at x = 6 and the ground in front of it (below the band: it clears down to it), as
// the lidar sees them from afar: everything up to the wall is seen.
std::vector<Eigen::Vector3d> wallAndGround()
{
  auto pts = wall(6.05);
  for (double x = 0.5; x <= 6.0; x += 0.05) {
    for (double y = -3.0; y <= 3.0; y += 0.1) {pts.emplace_back(x, y, 0.0);}
  }
  return pts;
}

TEST(OccupancyMap, SpaceUnderAnObstacleThatAppearsInSeenSpaceBecomesUnseen)
{
  for (const double depth : {0.0, 2.0}) {
    MapOptions o;
    o.unsee_below_new = depth;
    OccupancyMap map(o);
    for (int i = 0; i < 3; ++i) {map.insert(wallAndGround(), kOrigin);}  // seen free to x = 6
    const Eigen::Vector3d below(3.1, 0.0, 1.0);
    ASSERT_TRUE(map.snapshot()->isSeen(coordOf(below, 0.2)));
    // Beside the door (more than a voxel away from it): their seen state, before.
    std::vector<Bonxai::CoordT> beside;
    for (const double y : {-2.0, -1.6, 1.6, 2.0}) {
      for (const double z : {0.6, 1.0, 1.4}) {beside.push_back(coordOf({3.1, y, z}, 0.2));}
    }
    std::vector<bool> seen_before;
    for (const auto & c : beside) {seen_before.push_back(map.snapshot()->isSeen(c));}
    for (int i = 0; i < 4; ++i) {map.insert(doorTop(), kOrigin);}
    const auto snap = map.snapshot();
    ASSERT_TRUE(snap->isOccupied(coordOf({3.05, 0.0, 2.0}, 0.2)));
    const CollisionWorld world(snap, Eigen::Vector3d(0.9, 0.9, 0.6));
    if (depth == 0.0) {
      // Off: the space under the door keeps its old "seen free": a path can duck under it.
      EXPECT_TRUE(snap->isSeen(coordOf(below, 0.2)));
      EXPECT_TRUE(world.isFree(below));
      EXPECT_EQ(map.unseenBelowNew(), 0u);
    } else {
      // On: unseen below it, down to the band; the space under the door is blocked.
      EXPECT_FALSE(snap->isSeen(coordOf(below, 0.2)));
      EXPECT_FALSE(snap->isSeen(coordOf({3.1, 0.0, 0.4}, 0.2)));
      EXPECT_FALSE(world.isFree(below));
      EXPECT_GT(map.unseenBelowNew(), 0u);
      // Beside the door nothing changed.
      for (size_t i = 0; i < beside.size(); ++i) {EXPECT_EQ(snap->isSeen(beside[i]), seen_before[i]);}
      // Once the sensors see through it again it is free again.
      for (int i = 0; i < 3; ++i) {map.insert(wallAndGround(), kOrigin);}
      EXPECT_TRUE(map.snapshot()->isSeen(coordOf(below, 0.2)));
    }
  }
}

TEST(OccupancyMap, OnlySomethingNewUpCloseMakesTheSpaceUnderItUnseen)
{
  // Beyond unsee_max_range: the door top 3 m away, the range 2 m.
  {
    MapOptions o;
    o.unsee_max_range = 2.0;
    OccupancyMap map(o);
    for (int i = 0; i < 3; ++i) {map.insert(wallAndGround(), kOrigin);}
    for (int i = 0; i < 4; ++i) {map.insert(doorTop(), kOrigin);}
    EXPECT_EQ(map.unseenBelowNew(), 0u);
    EXPECT_TRUE(map.snapshot()->isSeen(coordOf({3.1, 0.0, 1.0}, 0.2)));
  }
  // Next to an existing surface: a wall at x = 3 already mapped, then voxels just in front of
  // its face turn occupied (the face seen a voxel off, at a grazing angle).
  {
    OccupancyMap map(MapOptions{});
    std::vector<Eigen::Vector3d> scene = wallAndGround();
    for (double y = -1.0; y <= 1.0; y += 0.05) {
      for (double z = 0.5; z <= 3.0; z += 0.05) {scene.emplace_back(3.25, y, z);}
    }
    for (int i = 0; i < 4; ++i) {map.insert(scene, kOrigin);}
    std::vector<Eigen::Vector3d> off_face;
    for (double y = -1.0; y <= 1.0; y += 0.05) {
      for (double z = 1.6; z <= 3.0; z += 0.05) {off_face.emplace_back(3.05, y, z);}
    }
    for (int i = 0; i < 4; ++i) {map.insert(off_face, kOrigin);}
    ASSERT_TRUE(map.snapshot()->isOccupied(coordOf({3.05, 0.0, 2.0}, 0.2)));
    EXPECT_EQ(map.unseenBelowNew(), 0u);
  }
}

TEST(OccupancyMap, RaysWithoutAReturnClearAndSeeSpace)
{
  OccupancyMap map(MapOptions{});
  // Nothing within the lidar's range ahead along +x: free ends 8 m out, some above the band.
  std::vector<Eigen::Vector3d> ends;
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    for (double z = 1.0; z <= 3.0; z += 0.05) {ends.emplace_back(8.0, y, z);}
  }
  ends.emplace_back(2.0, 0.0, 9.0);  // up through max_z: cleared to the band, not beyond
  EXPECT_EQ(map.insert({}, kOrigin, ends), 0u);
  auto snap = map.snapshot();
  EXPECT_EQ(snap->size(), 0u);  // nothing hit
  EXPECT_TRUE(snap->isSeen(coordOf({4.0, 0.0, 2.0}, 0.2)));
  EXPECT_TRUE(snap->isSeen(coordOf({7.9, 0.0, 2.0}, 0.2)));
  EXPECT_FALSE(snap->isSeen(coordOf({9.0, 0.0, 2.0}, 0.2)));  // beyond the end
  EXPECT_FALSE(snap->isSeen(coordOf({2.0, 0.0, 6.5}, 0.2)));  // above max_z (6 m)

  // A wall mapped before is lowered by rays that now return nothing through it (it moved
  // away), and a hit in the same scan wins over a free end in its voxel.
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  ASSERT_TRUE(map.snapshot()->isOccupied(coordOf({5.05, 0.0, 2.0}, 0.2)));
  map.insert({{5.05, 0.5, 2.0}}, kOrigin, {{5.05, 0.5, 2.0}});
  EXPECT_TRUE(map.snapshot()->isOccupied(coordOf({5.05, 0.5, 2.0}, 0.2)));
  for (int i = 0; i < 10; ++i) {map.insert({}, kOrigin, ends);}
  snap = map.snapshot();
  EXPECT_FALSE(snap->isOccupied(coordOf({5.05, 0.0, 2.0}, 0.2)));
  EXPECT_TRUE(snap->isOccupied(coordOf({5.05, 2.5, 2.0}, 0.2)));  // no ray went there
  // Non-finite ends are ignored.
  EXPECT_EQ(map.insert({}, kOrigin, {{std::numeric_limits<double>::infinity(), 0.0, 2.0}}), 0u);
}

TEST(OccupancyMap, ResetEmptiesTheMap)
{
  OccupancyMap map(MapOptions{});
  map.insert(wall(5.05), kOrigin);
  ASSERT_GT(map.snapshot()->size(), 0u);
  map.reset();
  EXPECT_EQ(map.snapshot()->size(), 0u);
}

TEST(CollisionWorld, EmptyMapIsFree)
{
  CollisionWorld w(nullptr, Eigen::Vector3d::Ones());
  EXPECT_FALSE(w.hasMap());
  EXPECT_TRUE(w.isFree({0, 0, 0}));
  EXPECT_EQ(w.clearance({0, 0, 0}), std::numeric_limits<double>::max());
}

TEST(CollisionWorld, BoxAgainstWall)
{
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  CollisionWorld w(map.snapshot(), Eigen::Vector3d::Ones());  // half-size 0.5
  // wall voxels span x in [5.0, 5.2)
  EXPECT_TRUE(w.isFree({2.0, 0.0, 2.0}));
  EXPECT_TRUE(w.isFree({4.5, 0.0, 2.0}));    // face touches x = 5.0
  EXPECT_FALSE(w.isFree({4.51, 0.0, 2.0}));
  EXPECT_FALSE(w.isFree({5.1, 0.0, 2.0}));
  EXPECT_TRUE(w.isFree({5.7, 0.0, 2.0}));    // behind the wall, face touches x = 5.2
  EXPECT_FALSE(w.isSegmentFree({2.0, 0.0, 2.0}, {7.0, 0.0, 2.0}, 0.1));
  EXPECT_TRUE(w.isSegmentFree({2.0, -1.0, 2.0}, {4.0, 1.0, 2.0}, 0.1));

  EXPECT_NEAR(w.clearance({3.0, 0.0, 2.0}), 1.5, 1e-9);  // box face x = 3.5
  EXPECT_EQ(w.clearance({5.0, 0.0, 2.0}), 0.0);
}

TEST(CollisionWorld, NonFiniteOrHugePositionsAreNotFree)
{
  OccupancyMap map(MapOptions{});
  map.insert(wall(5.05), kOrigin);
  CollisionWorld w(map.snapshot(), Eigen::Vector3d::Ones());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  // These used to become an INT_MIN..INT_MAX voxel loop, i.e. a hang.
  EXPECT_FALSE(w.isFree({nan, 0.0, 2.0}));
  EXPECT_FALSE(w.isFree({0.0, inf, 2.0}));
  EXPECT_FALSE(w.isFree({1e12, 0.0, 2.0}));
  EXPECT_EQ(w.clearance({nan, 0.0, 2.0}), 0.0);
  EXPECT_FALSE(w.isSegmentFree({0.0, 0.0, 2.0}, {nan, 0.0, 2.0}, 0.1));
}

TEST(CollisionWorld, ClearanceMatchesBruteForce)
{
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {
    map.insert(wall(5.05), kOrigin);
    map.insert(wall(-4.03), kOrigin);
  }
  const auto snap = map.snapshot();
  const Eigen::Vector3d size(1.2, 1.2, 0.9);
  CollisionWorld w(snap, size);
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> ux(-8, 8), uy(-6, 6), uz(0, 5);
  const Eigen::Vector3d reach = 0.5 * size + Eigen::Vector3d::Constant(0.1);
  for (int i = 0; i < 200; ++i) {
    const Eigen::Vector3d p(ux(rng), uy(rng), uz(rng));
    double best = std::numeric_limits<double>::max();
    for (const auto & c : snap->voxels()) {
      const Eigen::Vector3d centre = (Eigen::Vector3d(c.x, c.y, c.z) + Eigen::Vector3d::Constant(0.5)) * 0.2;
      best = std::min(best, ((centre - p).cwiseAbs() - reach).cwiseMax(0.0).norm());
    }
    EXPECT_NEAR(w.clearance(p), best, 1e-9);
    EXPECT_EQ(w.isFree(p), best > 0.0) << p.transpose();
  }
}

TEST(CollisionWorld, UnseenSpaceUnderAnObstacleIsNotFree)
{
  // Only the top of something 5 m ahead was mapped: a band at z 1.0 .. 1.6, seen from
  // z = 1.3; nothing is known under it.
  MapOptions opt;
  opt.min_z = 0.0;
  OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> band;
  for (double y = -0.3; y <= 0.3; y += 0.05) {
    for (double z = 1.0; z <= 1.6; z += 0.05) {band.emplace_back(5.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(band, {0.0, 0.0, 1.3});}
  const Eigen::Vector3d box(0.6, 0.6, 0.4);
  const Eigen::Vector3d under(5.1, 0.0, 0.6);   // box z 0.4 .. 0.8, under the band
  EXPECT_FALSE(CollisionWorld(map.snapshot(), box).isFree(under));
  EXPECT_TRUE(CollisionWorld(map.snapshot(), box, {}, 0.0).isFree(under));  // rule off
  EXPECT_TRUE(CollisionWorld(map.snapshot(), box).isFree({3.0, 0.0, 0.6}));  // not under it
  EXPECT_TRUE(CollisionWorld(map.snapshot(), box).isFree({5.1, 0.0, 2.2}));  // above it
  // Farther above than the reach: free.
  EXPECT_TRUE(CollisionWorld(map.snapshot(), box, {}, 0.1).isFree(under));
  // The lidar sees through the gap under it (rays at z 0.9 past it): flyable.
  std::vector<Eigen::Vector3d> beyond;
  for (double y = -0.5; y <= 0.5; y += 0.05) {beyond.emplace_back(9.0, y, 0.9);}
  for (int i = 0; i < 3; ++i) {map.insert(beyond, {0.0, 0.0, 0.9});}
  EXPECT_TRUE(CollisionWorld(map.snapshot(), box).isFree(under));
}

TEST(CollisionWorld, SeenFractionAndTheFirstUnseenPartOfAPath)
{
  // A wall at x = 5 seen from the origin: the space in front is seen, behind it is not.
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  const auto snap = map.snapshot();
  const CollisionWorld world(snap, Eigen::Vector3d(0.9, 0.9, 0.6));
  EXPECT_GT(world.seenFraction({2.0, 0.0, 2.0}), 0.9);
  EXPECT_DOUBLE_EQ(world.seenFraction({8.0, 0.0, 2.0}), 0.0);
  EXPECT_DOUBLE_EQ(world.seenFraction({2.0, 0.0, std::nan("")}), 0.0);
  // countSeen agrees with isSeen voxel by voxel.
  const Bonxai::CoordT lo{20, -5, 7}, hi{30, 5, 12};
  size_t n = 0;
  for (int32_t x = lo.x; x <= hi.x; ++x) {
    for (int32_t y = lo.y; y <= hi.y; ++y) {
      for (int32_t z = lo.z; z <= hi.z; ++z) {n += snap->isSeen({x, y, z});}
    }
  }
  EXPECT_EQ(snap->countSeen(lo, hi), n);
  EXPECT_GT(n, 0u);

  // A path through the wall and on: unseen where the box reaches past the wall.
  const uav_nav_core::ArcLengthPath path({{0.0, 0.0, 2.0}, {9.0, 0.0, 2.0}});
  const auto s = uav_nav_core::firstUnseen(world, path, 0.5, 9.0, 0.1, 0.6);
  ASSERT_TRUE(s.has_value());
  EXPECT_GT(*s, 4.5);
  EXPECT_LT(*s, 5.8);
  // Within the seen part only: nothing.
  EXPECT_FALSE(uav_nav_core::firstUnseen(world, path, 0.5, 4.0, 0.1, 0.6).has_value());
  // A map without a seen layer limits nothing.
  const auto no_seen = std::make_shared<const uav_nav_core::OccupancySnapshot>(0.2, snap->voxels());
  const CollisionWorld blind(no_seen, Eigen::Vector3d(0.9, 0.9, 0.6));
  EXPECT_DOUBLE_EQ(blind.seenFraction({8.0, 0.0, 2.0}), 1.0);
  EXPECT_FALSE(uav_nav_core::firstUnseen(blind, path, 0.5, 9.0, 0.1, 0.6).has_value());
}

TEST(CollisionWorld, OverAWallOnlyWhereItsTopHasBeenSeen)
{
  // A wall at x = 5 seen from 2 m up to its 4 m top: the space over it is unseen.
  MapOptions opt;
  opt.max_z = 8.0;
  OccupancyMap map(opt);
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  const std::vector<Eigen::Vector3d> over{{0.0, 0.0, 6.0}, {9.0, 0.0, 6.0}};
  {
    const CollisionWorld w(map.snapshot(), Eigen::Vector3d(0.9, 0.9, 0.6));
    EXPECT_TRUE(w.isAboveObstacle({5.1, 0.0, 6.0}, 0.5));
    EXPECT_FALSE(w.isAboveObstacle({2.0, 0.0, 6.0}, 0.5));
    // Only up to z_floor: nothing occupied between 4.5 m and the box.
    EXPECT_FALSE(w.isAboveObstacle({5.1, 0.0, 6.0}, 4.5));
    const auto p = uav_nav_core::firstUnseenOverObstacle(w, over, 0.5, 4.0, 0.1, 0.6);
    ASSERT_TRUE(p.has_value());
    EXPECT_NEAR(p->x(), 4.8, 0.3);
    // Only higher than above_z: nothing.
    EXPECT_FALSE(uav_nav_core::firstUnseenOverObstacle(w, over, 0.5, 6.5, 0.1, 0.6).has_value());
    // Off: nothing.
    EXPECT_FALSE(uav_nav_core::firstUnseenOverObstacle(w, over, 0.5, 4.0, 0.1, 0.0).has_value());
    // A route that is not over the wall: nothing, unseen or not.
    const std::vector<Eigen::Vector3d> beside{{0.0, 6.0, 6.0}, {9.0, 6.0, 6.0}};
    EXPECT_FALSE(uav_nav_core::firstUnseenOverObstacle(w, beside, 0.5, 4.0, 0.1, 0.6).has_value());
  }
  // Seen from 6 m (rays over the wall to something farther away): the route over is fine.
  std::vector<Eigen::Vector3d> far;
  for (double y = -3.0; y <= 3.0; y += 0.05) {
    for (double z = 5.0; z <= 7.0; z += 0.05) {far.emplace_back(12.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(far, {0.0, 0.0, 6.0});}
  const CollisionWorld w(map.snapshot(), Eigen::Vector3d(0.9, 0.9, 0.6));
  EXPECT_FALSE(uav_nav_core::firstUnseenOverObstacle(w, over, 0.5, 4.0, 0.1, 0.6).has_value());
}

TEST(CollisionWorld, ShortcutKeepsTheEndsAndStaysFree)
{
  // The wall at x = 5 spans y in [-3, 3]: a wiggly path round its end, past y = 4.
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  const CollisionWorld w(map.snapshot(), Eigen::Vector3d(0.9, 0.9, 0.6));
  const std::vector<Eigen::Vector3d> wiggly{
    {0.0, 0.0, 2.0}, {1.0, 0.5, 2.0}, {2.0, 1.5, 2.0}, {2.5, 3.0, 2.0}, {4.0, 4.2, 2.0},
    {5.0, 4.5, 2.0}, {6.0, 4.2, 2.0}, {7.5, 3.0, 2.0}, {9.0, 1.0, 2.0}, {10.0, 0.0, 2.0}};
  for (size_t i = 1; i < wiggly.size(); ++i) {ASSERT_TRUE(w.isSegmentFree(wiggly[i - 1], wiggly[i], 0.1));}
  const auto out = uav_nav_core::shortcut(w, wiggly, 0.1);
  EXPECT_EQ(out.front(), wiggly.front());
  EXPECT_EQ(out.back(), wiggly.back());
  EXPECT_LT(out.size(), wiggly.size());
  EXPECT_LT(uav_nav_core::polylineLength(out), uav_nav_core::polylineLength(wiggly));
  for (size_t i = 1; i < out.size(); ++i) {EXPECT_TRUE(w.isSegmentFree(out[i - 1], out[i], 0.1));}
  // Nothing in the way: one straight leg.
  const std::vector<Eigen::Vector3d> open{{0.0, 0.0, 2.0}, {1.0, 0.3, 2.0}, {2.0, 0.0, 2.0}};
  EXPECT_EQ(uav_nav_core::shortcut(w, open, 0.1).size(), 2u);
}

TEST(CollisionWorld, WayOutOfAnObstacle)
{
  // A wall at x = 5.0 .. 5.2 (z up to ~4 m), the vehicle box (1 m) half in it.
  OccupancyMap map(MapOptions{});
  for (int i = 0; i < 3; ++i) {map.insert(wall(5.05), kOrigin);}
  CollisionWorld w(map.snapshot(), Eigen::Vector3d::Ones());
  // Free already: nothing to do.
  EXPECT_FALSE(uav_nav_core::findWayOut(w, {3.0, 0.0, 2.0}, 2.0, 0.3, 0.5, 6.5));
  // Box face at x = 5.4: the shortest way is back, to x <= 4.5, plus the margin.
  const auto out = uav_nav_core::findWayOut(w, {4.9, 0.0, 2.0}, 2.0, 0.3, 0.5, 6.5);
  ASSERT_TRUE(out);
  EXPECT_FALSE(out->up);
  EXPECT_TRUE(w.isFree(out->position));
  EXPECT_LT(out->position.x(), 4.5 - 0.3 + 1e-6);
  EXPECT_NEAR(out->distance, 0.7, 0.11);
  // Not enough room within the reach: nothing.
  EXPECT_FALSE(uav_nav_core::findWayOut(w, {4.9, 0.0, 2.0}, 0.3, 0.3, 0.5, 6.5));
}

namespace
{

// Largest distance of the polyline's points from the corner point `v`'s straight path, and
// whether every point but the ends lies at distance r from some centre (an arc).
double distanceToCorner(const std::vector<Eigen::Vector3d> & pts, const Eigen::Vector3d & v)
{
  double d = 1e9;
  for (const auto & p : pts) {d = std::min(d, (p - v).norm());}
  return d;
}

}  // namespace

TEST(RoundCorners, ACornerInOpenSpaceBecomesAnArcOfMaxRadius)
{
  CollisionWorld world(nullptr, {1.2, 1.2, 0.9});
  const std::vector<Eigen::Vector3d> l{{0, -5, 2}, {0, 0, 2}, {5, 0, 2}};
  uav_nav_core::CornerRounding o;
  o.max_radius = 2.0;
  const auto out = uav_nav_core::roundCorners(world, l, o);
  ASSERT_GT(out.size(), 5u);
  EXPECT_TRUE(out.front().isApprox(l.front()));
  EXPECT_TRUE(out.back().isApprox(l.back()));
  // The arc of radius 2 around (2, -2): its points are 2 m from the centre, and it passes
  // r (sqrt(2) - 1) = 0.83 m from the corner.
  const Eigen::Vector3d c(2.0, -2.0, 2.0);
  for (size_t i = 1; i + 1 < out.size(); ++i) {EXPECT_NEAR((out[i] - c).norm(), 2.0, 1e-9);}
  EXPECT_NEAR(distanceToCorner(out, l[1]), 2.0 * (std::sqrt(2.0) - 1.0), 1e-9);
  EXPECT_LT(uav_nav_core::polylineLength(out), uav_nav_core::polylineLength(l));
  // Consecutive points at most `step` apart along the arc.
  for (size_t i = 2; i + 2 < out.size(); ++i) {EXPECT_LE((out[i] - out[i - 1]).norm(), 0.2 + 1e-9);}
}

TEST(RoundCorners, AnObstacleInsideTheTurnShrinksTheArc)
{
  // A box inside the turn, 1 m from both legs.
  CollisionWorld world(
    nullptr, {1.2, 1.2, 0.9}, {Eigen::AlignedBox3d(Eigen::Vector3d(1.0, -3.0, 0.0), Eigen::Vector3d(3.0, -1.0, 4.0))});
  const std::vector<Eigen::Vector3d> l{{0, -5, 2}, {0, 0, 2}, {5, 0, 2}};
  ASSERT_TRUE(world.isSegmentFree(l[0], l[1], 0.05));
  ASSERT_TRUE(world.isSegmentFree(l[1], l[2], 0.05));
  uav_nav_core::CornerRounding o;
  o.max_radius = 2.0;
  const auto out = uav_nav_core::roundCorners(world, l, o);
  for (size_t i = 1; i < out.size(); ++i) {EXPECT_TRUE(world.isSegmentFree(out[i - 1], out[i], 0.05));}
  // Radius 2 would graze the box; 1 m fits.
  const double d = distanceToCorner(out, l[1]);
  EXPECT_NEAR(d, 1.0 * (std::sqrt(2.0) - 1.0), 1e-9);
}

TEST(RoundCorners, ShortSegmentsAndNoRoomKeepTheShape)
{
  CollisionWorld world(nullptr, {1.2, 1.2, 0.9});
  uav_nav_core::CornerRounding o;
  // Zig-zag with 1 m legs: each corner gets at most half a leg, r = 0.5 / tan(45 deg).
  const std::vector<Eigen::Vector3d> zz{{0, 0, 2}, {1, 0, 2}, {1, 1, 2}, {2, 1, 2}, {2, 2, 2}};
  const auto out = uav_nav_core::roundCorners(world, zz, o);
  EXPECT_TRUE(out.front().isApprox(zz.front()));
  EXPECT_TRUE(out.back().isApprox(zz.back()));
  EXPECT_NEAR(distanceToCorner(out, zz[2]), 0.5 * (std::sqrt(2.0) - 1.0), 1e-9);
  // A straight line and a reversal are left alone; off leaves everything alone.
  const std::vector<Eigen::Vector3d> straight{{0, 0, 2}, {1, 0, 2}, {3, 0, 2}};
  EXPECT_EQ(uav_nav_core::roundCorners(world, straight, o).size(), 3u);
  const std::vector<Eigen::Vector3d> back{{0, 0, 2}, {3, 0, 2}, {1, 0, 2}};
  EXPECT_EQ(uav_nav_core::roundCorners(world, back, o).size(), 3u);
  o.max_radius = 0.0;
  EXPECT_EQ(uav_nav_core::roundCorners(world, zz, o).size(), zz.size());
}

TEST(RoundCorners, NoFreeArcKeepsTheCorner)
{
  // Obstacles hugging the inside of the corner: no arc of min_radius fits.
  CollisionWorld world(
    nullptr, {1.2, 1.2, 0.9}, {Eigen::AlignedBox3d(Eigen::Vector3d(0.61, -3.0, 0.0), Eigen::Vector3d(3.0, -0.61, 4.0))});
  const std::vector<Eigen::Vector3d> l{{0, -5, 2}, {0, 0, 2}, {5, 0, 2}};
  ASSERT_TRUE(world.isSegmentFree(l[0], l[1], 0.05));
  ASSERT_TRUE(world.isSegmentFree(l[1], l[2], 0.05));
  const auto out = uav_nav_core::roundCorners(world, l, uav_nav_core::CornerRounding{});
  ASSERT_EQ(out.size(), 3u);
  EXPECT_TRUE(out[1].isApprox(l[1]));
}
