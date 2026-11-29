// Climb and back-up geometry: climbing stops below obstacles and, with require_seen, at the
// edge of seen space; backing up follows the trail and stops before a new obstacle.
#include <gtest/gtest.h>

#include <vector>

#include "uav_behavior_server/behaviors.hpp"
#include "uav_nav_core/occupancy_map.hpp"

using uav_behavior_server::backUpPath;
using uav_behavior_server::climbAltitude;
using uav_behavior_server::Trail;
using uav_nav_core::CollisionWorld;

namespace
{

const Eigen::Vector3d kBox(0.6, 0.6, 0.4);

// A ceiling at z = 4 m over x, y in [-2, 2], scanned from below and from the side so the
// space under it is seen; the space above it never is.
std::shared_ptr<const uav_nav_core::OccupancySnapshot> ceilingMap()
{
  uav_nav_core::MapOptions opt;
  opt.max_z = 10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> ceiling;
  for (double x = -2.0; x <= 2.0; x += 0.05) {
    for (double y = -2.0; y <= 2.0; y += 0.05) {ceiling.emplace_back(x, y, 4.05);}
  }
  for (int i = 0; i < 3; ++i) {
    for (double ox : {-0.3, 0.0, 0.3}) {map.insert(ceiling, {ox, 0.0, 1.0});}
  }
  return map.snapshot();
}

}  // namespace

TEST(Climb, StopsBelowTheCeiling)
{
  const CollisionWorld world(ceilingMap(), kBox);
  // Ceiling voxels from z = 4.0: the 0.4 m box (0.2 m half) can rise to 3.8 m.
  const double z = climbAltitude(world, {0.0, 0.0, 2.0}, 8.0, 0.1, false);
  EXPECT_NEAR(z, 3.8, 0.11);
  EXPECT_LE(z, 3.8 + 1e-9);
  EXPECT_TRUE(world.isFree({0.0, 0.0, z}));
  // Capped by z_max.
  EXPECT_NEAR(climbAltitude(world, {0.0, 0.0, 2.0}, 3.0, 0.1, false), 3.0, 1e-9);
}

TEST(Climb, RequireSeenStopsAtTheEdgeOfSeenSpace)
{
  const CollisionWorld world(ceilingMap(), kBox);
  // Next to the ceiling, nothing above blocks, but the lidar under it saw only so far up.
  const Eigen::Vector3d beside(3.0, 0.0, 2.0);
  const double blind = climbAltitude(world, beside, 8.0, 0.1, false);
  const double seen = climbAltitude(world, beside, 8.0, 0.1, true);
  EXPECT_NEAR(blind, 8.0, 1e-9);
  EXPECT_LT(seen, blind);
  EXPECT_GE(seen, beside.z());
  // Without a seen layer it does not climb at all.
  const CollisionWorld no_seen(
    std::make_shared<const uav_nav_core::OccupancySnapshot>(0.2, ceilingMap()->voxels()), kBox);
  EXPECT_NEAR(climbAltitude(no_seen, beside, 8.0, 0.1, true), beside.z(), 1e-9);
}

TEST(BackUp, FollowsTheTrailBackAndStopsBeforeAnObstacle)
{
  Trail trail(0.3, 50.0);
  for (double x = 0.0; x <= 10.0; x += 0.1) {trail.add({x, 0.0, 2.0});}
  // An L turn at the end: from (10, 0) to (10, 3).
  for (double y = 0.1; y <= 3.0; y += 0.1) {trail.add({10.0, y, 2.0});}
  ASSERT_GT(trail.points().size(), 10u);
  EXPECT_NEAR(trail.length(), 12.9, 0.3);

  const CollisionWorld free_world(nullptr, kBox);
  const Eigen::Vector3d here(10.0, 3.0, 2.0);
  const auto path = backUpPath(free_world, trail.points(), here, 5.0, 0.1);
  ASSERT_GE(path.size(), 3u);
  EXPECT_TRUE(path.front().isApprox(here));
  double len = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {len += (path[i] - path[i - 1]).norm();}
  EXPECT_NEAR(len, 5.0, 1e-6);
  EXPECT_NEAR(path.back().x(), 8.0, 0.35);  // 3 m back down the leg, 2 m along the first one
  EXPECT_NEAR(path.back().y(), 0.0, 0.35);

  // Something now stands at (9, 0): stop a step before it.
  const CollisionWorld blocked(
    nullptr, kBox, {Eigen::AlignedBox3d(Eigen::Vector3d(8.8, -0.5, 1.0), Eigen::Vector3d(9.2, 0.5, 3.0))});
  const auto short_path = backUpPath(blocked, trail.points(), here, 5.0, 0.1);
  ASSERT_GE(short_path.size(), 2u);
  for (const auto & p : short_path) {EXPECT_TRUE(blocked.isFree(p));}
  EXPECT_GT(short_path.back().x(), 9.4);
  // No trail, no way back.
  EXPECT_TRUE(backUpPath(free_world, {}, here, 5.0, 0.1).empty());

  trail.truncateAt({10.0, 0.0, 2.0});
  EXPECT_NEAR(trail.points().back().y(), 0.0, 0.31);
}
