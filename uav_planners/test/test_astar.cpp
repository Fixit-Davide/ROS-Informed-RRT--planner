#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_planners/astar.hpp"

using namespace uav_nav_core;
using uav_planners::AStar;
using uav_planners::AStarOptions;

namespace
{

const Eigen::Vector3d kMin(-10.0, -7.0, 0.5), kMax(10.0, 7.0, 4.0);
const Eigen::Vector3d kBox(1.2, 1.2, 0.9);  // robot.size + planning_margin

// Wall x = 5.05 over y in [-7.5, 7.5], z in [0.3, 4.6], minus the gap y in [gap_lo, gap_hi].
std::shared_ptr<const OccupancySnapshot> wallMap(double gap_lo, double gap_hi)
{
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> pts;
  for (double y = -7.5; y <= 7.5; y += 0.05) {
    if (y > gap_lo && y < gap_hi) {continue;}
    for (double z = 0.3; z <= 4.6; z += 0.05) {pts.emplace_back(5.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(pts, {0.0, 0.0, 2.0});}
  return map.snapshot();
}

}  // namespace

TEST(AStar, StraightLineInFreeSpace)
{
  CollisionWorld world(nullptr, kBox);
  AStar planner(AStarOptions{});
  const Eigen::Vector3d s(-8.0, -5.0, 1.0), g(8.3, 6.1, 3.7);
  const auto plan = planner.plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(plan.success);
  ASSERT_EQ(plan.path.size(), 2u);  // shortcut to the direct segment
  EXPECT_TRUE(plan.path.front().isApprox(s));
  EXPECT_TRUE(plan.path.back().isApprox(g));
  EXPECT_NEAR(plan.length, (g - s).norm(), 1e-9);
}

TEST(AStar, GoesThroughTheGapInAWall)
{
  CollisionWorld world(wallMap(2.0, 4.0), kBox);
  AStar planner(AStarOptions{});
  const Eigen::Vector3d s(0.0, -3.0, 2.0), g(8.0, -3.0, 2.0);
  const auto t0 = std::chrono::steady_clock::now();
  const auto plan = planner.plan(world, kMin, kMax, s, g);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(plan.success);
  EXPECT_TRUE(plan.path.front().isApprox(s));
  EXPECT_TRUE(plan.path.back().isApprox(g));
  EXPECT_GT(plan.length, (g - s).norm() + 4.0);  // detour of ~2 x 6 m sideways
  for (size_t i = 1; i < plan.path.size(); ++i) {
    // same sampling step as the planner's (and OMPL's) segment checks
    EXPECT_TRUE(world.isSegmentFree(plan.path[i - 1], plan.path[i], 0.1))
      << i << ": " << plan.path[i - 1].transpose() << " -> " << plan.path[i].transpose();
  }
  // It crosses x = 5 inside the gap.
  bool crossed = false;
  for (size_t i = 1; i < plan.path.size(); ++i) {
    const auto & a = plan.path[i - 1], & b = plan.path[i];
    if ((a.x() - 5.1) * (b.x() - 5.1) <= 0.0) {
      const double t = (5.1 - a.x()) / (b.x() - a.x());
      const double y = a.y() + t * (b.y() - a.y());
      EXPECT_GT(y, 2.0);
      EXPECT_LT(y, 4.0);
      crossed = true;
    }
  }
  EXPECT_TRUE(crossed);
  EXPECT_LE(plan.path.size(), 6u);
  RecordProperty("plan_ms", std::to_string(ms));
  std::printf("  gap route: %zu points, %.2f m, %zu expansions, %.1f ms\n", plan.path.size(),
    plan.length, plan.expansions, ms);
}

TEST(AStar, FailsWhenTheWallIsClosed)
{
  CollisionWorld world(wallMap(100.0, 100.0), kBox);
  AStar planner(AStarOptions{});
  const auto plan = planner.plan(world, kMin, kMax, {0.0, 0.0, 2.0}, {8.0, 0.0, 2.0});
  EXPECT_FALSE(plan.success);
  EXPECT_GT(plan.expansions, 0u);
}

TEST(AStar, StartInsideTheInflatedWallIsSnapped)
{
  CollisionWorld world(wallMap(2.0, 4.0), kBox);
  ASSERT_FALSE(world.isFree({4.6, -3.0, 2.0}));
  AStar planner(AStarOptions{});
  const auto plan = planner.plan(world, kMin, kMax, {4.6, -3.0, 2.0}, {-5.0, -3.0, 2.0});
  ASSERT_TRUE(plan.success);
  EXPECT_TRUE(plan.path.front().isApprox(Eigen::Vector3d(4.6, -3.0, 2.0)));
  EXPECT_TRUE(world.isFree(plan.path[1]));
}

namespace
{

// A low wall x = 5.05, y in [-3, 3], z up to 2.0 m: over it or around it.
std::shared_ptr<const OccupancySnapshot> lowWallMap()
{
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> pts;
  for (double y = -3.0; y <= 3.0; y += 0.05) {
    for (double z = 0.3; z <= 2.0; z += 0.05) {pts.emplace_back(5.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(pts, {0.0, 0.0, 1.5});}
  return map.snapshot();
}

double climbOf(const std::vector<Eigen::Vector3d> & path)
{
  double up = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {up += std::max(0.0, path[i].z() - path[i - 1].z());}
  return up;
}

}  // namespace

TEST(AStar, ClimbWeightTradesGoingOverForGoingAround)
{
  CollisionWorld world(lowWallMap(), kBox);
  const Eigen::Vector3d s(2.0, 0.0, 1.2), g(8.0, 0.0, 1.2);
  // Length only: over the wall is shorter than around it.
  const auto over = AStar(AStarOptions{}).plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(over.success);
  EXPECT_GT(climbOf(over.path), 1.0);
  // Climbing costs 3 m per metre: around it (~3.5 m sideways and back) is cheaper.
  AStarOptions o;
  o.climb_weight = 3.0;
  o.descent_weight = 1.0;
  const auto around = AStar(o).plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(around.success);
  EXPECT_LT(climbOf(around.path), 0.5);
  EXPECT_GT(around.length, over.length);
  for (size_t i = 1; i < around.path.size(); ++i) {
    EXPECT_TRUE(world.isSegmentFree(around.path[i - 1], around.path[i], 0.05));
  }
}

// Space seen only in a 1.6 m tube along a detour (0,-4) -> (4,-4) -> (4,4) -> (0,4) at 2 m:
// rays without a return from points along it. Nothing is occupied.
std::shared_ptr<const OccupancySnapshot> seenDetourMap()
{
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> sphere;
  for (double el = -1.4; el <= 1.41; el += 0.2) {
    for (double az = -M_PI; az < M_PI; az += 0.1) {
      sphere.emplace_back(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    }
  }
  const std::vector<Eigen::Vector3d> corners{{0, -4, 2}, {4, -4, 2}, {4, 4, 2}, {0, 4, 2}};
  for (size_t k = 1; k < corners.size(); ++k) {
    const Eigen::Vector3d a = corners[k - 1], b = corners[k];
    for (double t = 0.0; t <= 1.0; t += 0.25 / (b - a).norm()) {
      const Eigen::Vector3d o = a + (b - a) * t;
      std::vector<Eigen::Vector3d> ends;
      for (const auto & d : sphere) {ends.push_back(o + 1.6 * d);}
      map.insert({}, o, ends);
    }
  }
  return map.snapshot();
}

TEST(AStar, UnseenWeightPrefersSeenSpace)
{
  CollisionWorld world(seenDetourMap(), kBox);
  const Eigen::Vector3d s(0.0, -4.0, 2.0), g(0.0, 4.0, 2.0);
  const auto maxX = [](const std::vector<Eigen::Vector3d> & path) {
      double m = -1e9;
      for (const auto & p : path) {m = std::max(m, p.x());}
      return m;
    };
  // Unseen space is free: straight across.
  const auto straight = AStar(AStarOptions{}).plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(straight.success);
  EXPECT_EQ(straight.path.size(), 2u);
  // Unseen space costs 4x: along the seen detour, and the shortcuts keep to it.
  AStarOptions o;
  o.unseen_weight = 3.0;
  const AStar weighted(o);
  const auto detour = weighted.plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(detour.success);
  EXPECT_GT(maxX(detour.path), 3.0);
  EXPECT_GT(detour.length, 11.0);  // straight: 8 m; corners cut inside the tube
  EXPECT_LT(detour.length, 18.0);
  double cost = 0.0;
  for (size_t i = 1; i < detour.path.size(); ++i) {
    cost += weighted.segmentCost(world, detour.path[i - 1], detour.path[i]);
  }
  EXPECT_LT(cost, weighted.segmentCost(world, s, g));
  // A map with nothing seen at all (null map: no seen layer) changes nothing.
  CollisionWorld empty(nullptr, kBox);
  EXPECT_EQ(weighted.plan(empty, kMin, kMax, s, g).path.size(), 2u);
}

TEST(AStar, GoalInAnObstacleBoxIsMovedUpRatherThanDown)
{
  // A 2 m wide box from 1.2 to 2.0 m over the goal: no room beside it within the 1.2 m snap
  // radius. The 0.9 m tall planning box fits under it at 0.5 m (0.9 m down) or above it at
  // 2.5 m (1.1 m up).
  const Eigen::AlignedBox3d box(Eigen::Vector3d(4.0, -1.0, 1.2), Eigen::Vector3d(6.0, 1.0, 2.0));
  CollisionWorld world(nullptr, kBox, {box});
  const Eigen::Vector3d s(0.0, 0.0, 1.4), g(5.0, 0.2, 1.4);
  const auto up = AStar(AStarOptions{}).plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(up.success);
  EXPECT_NEAR(up.path.back().z(), 2.5, 1e-9);
  // Counting down as far as up: under it, the nearer one.
  AStarOptions o;
  o.snap_down_weight = 1.0;
  const auto down = AStar(o).plan(world, kMin, kMax, s, g);
  ASSERT_TRUE(down.success);
  EXPECT_NEAR(down.path.back().z(), 0.5, 1e-9);
}

namespace
{

// A 2 x 2 m pillar at the origin, from the ground to 4.6 m.
std::shared_ptr<const OccupancySnapshot> pillarMap()
{
  OccupancyMap map(MapOptions{});
  std::vector<Eigen::Vector3d> pts;
  for (double z = 0.3; z <= 4.6; z += 0.05) {
    for (double t = -1.0; t <= 1.0; t += 0.05) {
      pts.emplace_back(t, -1.0, z);
      pts.emplace_back(t, 1.0, z);
      pts.emplace_back(-1.0, t, z);
      pts.emplace_back(1.0, t, z);
    }
  }
  for (int i = 0; i < 3; ++i) {map.insert(pts, {0.0, -5.0, 2.0});}
  return map.snapshot();
}

// Least clearance of the robot box along the route, sampled every 5 cm.
double leastClearance(const CollisionWorld & world, const std::vector<Eigen::Vector3d> & path)
{
  double least = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < path.size(); ++i) {
    const Eigen::Vector3d d = path[i] - path[i - 1];
    const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / 0.05)));
    for (int k = 0; k <= n; ++k) {
      least = std::min(least, world.clearance(path[i - 1] + d * (static_cast<double>(k) / n)));
    }
  }
  return least;
}

}  // namespace

TEST(AStar, ClearanceWeightKeepsTheRouteOffObstacles)
{
  // Past a pillar standing just off the straight line: the shortest route grazes its corner;
  // with the clearance cost it keeps about half a metre off (clearance_distance less the
  // 0.4 m lattice's rounding), a little longer.
  const auto map = pillarMap();
  const CollisionWorld world(map, kBox);
  const Eigen::Vector3d start(-7.0, 0.6, 1.5), goal(7.0, 0.6, 1.5);
  AStarOptions plain;
  plain.climb_weight = 1.0;
  const auto shortest = AStar(plain).plan(world, kMin, kMax, start, goal);
  AStarOptions clear = plain;
  clear.clearance_weight = 2.0;
  clear.clearance_distance = 1.0;
  const auto kept = AStar(clear).plan(world, kMin, kMax, start, goal);
  ASSERT_TRUE(shortest.success);
  ASSERT_TRUE(kept.success);
  const double c0 = leastClearance(world, shortest.path);
  const double c1 = leastClearance(world, kept.path);
  std::printf(
    "least clearance %.2f m -> %.2f m, length %.2f m -> %.2f m, field %.1f ms\n", c0, c1,
    shortest.length, kept.length, kept.field_ms);
  EXPECT_LT(c0, 0.3);
  EXPECT_GT(c1, 0.45);
  EXPECT_LT(kept.length, shortest.length + 1.5);
  // Every point of it is still free.
  for (size_t i = 1; i < kept.path.size(); ++i) {
    EXPECT_TRUE(world.isSegmentFree(kept.path[i - 1], kept.path[i], 0.05));
  }
}
