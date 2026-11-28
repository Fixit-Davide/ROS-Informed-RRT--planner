// The incremental snapshots: same voxels as Bonxai's own ProbabilisticMap, unchanged chunks
// shared between snapshots, exact deltas, box queries, save / load.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "bonxai_map/probabilistic_map.hpp"
#include "uav_nav_core/occupancy_map.hpp"

using uav_nav_core::ChunkBits;
using uav_nav_core::MapDelta;
using uav_nav_core::MapOptions;
using uav_nav_core::OccupancyMap;
using uav_nav_core::OccupancySnapshot;
using Bonxai::CoordT;

namespace
{

using CellSet = std::set<std::tuple<int, int, int>>;

CellSet toSet(const std::vector<CoordT> & v)
{
  CellSet s;
  for (const auto & c : v) {s.emplace(c.x, c.y, c.z);}
  return s;
}

// A scan from `origin`: random obstacles (boxes) seen as surface points, plus long rays that
// only clear space. Moving the boxes between scans makes voxels change state both ways.
std::vector<Eigen::Vector3d> randomScan(std::mt19937 & rng, const Eigen::Vector3d & origin)
{
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::vector<Eigen::Vector3d> pts;
  for (int b = 0; b < 6; ++b) {
    const Eigen::Vector3d centre = origin + Eigen::Vector3d(8.0 * u(rng), 8.0 * u(rng), 1.5 * u(rng));
    for (int i = 0; i < 300; ++i) {
      pts.push_back(centre + Eigen::Vector3d(0.6 * u(rng), 0.6 * u(rng), 0.6 * u(rng)));
    }
  }
  for (int i = 0; i < 400; ++i) {
    pts.push_back(origin + 30.0 * Eigen::Vector3d(u(rng), u(rng), 0.1 * u(rng)).normalized());
  }
  return pts;
}

}  // namespace

TEST(IncrementalMap, SameVoxelsAsBonxaiProbabilisticMap)
{
  for (const bool exact : {true, false}) {
    MapOptions opt;
    opt.min_z = -100.0;
    opt.max_z = 100.0;
    opt.exact_rays = exact;
    OccupancyMap map(opt);
    Bonxai::ProbabilisticMap ref(opt.resolution);
    auto o = ref.options();
    o.ray_mode = exact ? Bonxai::ProbabilisticMap::Options::RayMode::Exact :
      Bonxai::ProbabilisticMap::Options::RayMode::Approximate;
    ref.setOptions(o);

    std::mt19937 rng(42);
    for (int scan = 0; scan < 25; ++scan) {
      const Eigen::Vector3d origin(0.3 * scan, 0.1 * scan, 2.0);
      const auto pts = randomScan(rng, origin);
      map.insert(pts, origin);
      ref.insertPointCloud(pts, origin, opt.max_range);
      // Snapshots now and then: several scans may be folded into one snapshot.
      if (scan % 3 == 0 || scan == 24) {
        std::vector<CoordT> expected;
        ref.getOccupiedVoxels(expected);
        const auto snap = map.snapshot();
        ASSERT_EQ(toSet(snap->voxels()), toSet(expected)) << "scan " << scan << " exact " << exact;
        EXPECT_EQ(snap->size(), expected.size());
      }
    }
  }
}

TEST(IncrementalMap, SharesUnchangedChunksAndKeepsOldSnapshots)
{
  MapOptions opt;
  OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> left, right;
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    for (double z = 1.5; z <= 2.5; z += 0.05) {
      left.emplace_back(-6.05, y, z);
      right.emplace_back(6.05, y, z);
    }
  }
  const Eigen::Vector3d origin(0.0, 0.0, 2.0);
  for (int i = 0; i < 3; ++i) {map.insert(left, origin);}
  const auto s1 = map.snapshot();
  ASSERT_GT(s1->size(), 0u);
  EXPECT_EQ(map.snapshot(), s1);  // nothing changed: the same snapshot

  // Seeing the left wall again changes nothing either.
  map.insert(left, origin);
  EXPECT_EQ(map.snapshot(), s1);

  for (int i = 0; i < 3; ++i) {map.insert(right, origin);}
  const auto s2 = map.snapshot();
  ASSERT_NE(s2, s1);
  EXPECT_GT(s2->size(), s1->size());
  // The left wall's chunks are the very same objects in both snapshots.
  const CoordT left_key = ChunkBits::keyOf({static_cast<int>(std::floor(-6.05 / 0.2)), 0, 10});
  ASSERT_NE(s1->chunk(left_key), nullptr);
  EXPECT_EQ(s1->chunk(left_key), s2->chunk(left_key));
  // The old snapshot did not change.
  EXPECT_EQ(s1->size(), toSet(s1->voxels()).size());
  EXPECT_FALSE(s1->isOccupied({static_cast<int>(std::floor(6.05 / 0.2)), 0, 10}));
  EXPECT_TRUE(s2->isOccupied({static_cast<int>(std::floor(6.05 / 0.2)), 0, 10}));
}

TEST(IncrementalMap, DeltasAddUpToTheSnapshots)
{
  MapOptions opt;
  opt.min_z = -100.0;
  opt.max_z = 100.0;
  OccupancyMap map(opt);
  std::mt19937 rng(7);
  CellSet assembled;
  MapDelta delta;
  for (int scan = 0; scan < 20; ++scan) {
    const Eigen::Vector3d origin(0.2 * scan, 0.0, 2.0);
    map.insert(randomScan(rng, origin), origin);
    const auto snap = map.snapshot(&delta);
    for (const auto & c : delta.removed) {ASSERT_EQ(assembled.erase({c.x, c.y, c.z}), 1u);}
    for (const auto & c : delta.added) {ASSERT_TRUE(assembled.emplace(c.x, c.y, c.z).second);}
    ASSERT_EQ(assembled, toSet(snap->voxels())) << "scan " << scan;
  }
}

TEST(IncrementalMap, AnyOccupiedMatchesBruteForce)
{
  std::mt19937 rng(3);
  std::uniform_int_distribution<int> u(-20, 20);
  std::vector<CoordT> cells;
  for (int i = 0; i < 400; ++i) {cells.push_back({u(rng), u(rng), u(rng) / 2});}
  const OccupancySnapshot snap(0.2, cells);
  const CellSet set = toSet(cells);
  EXPECT_EQ(snap.size(), set.size());
  for (int q = 0; q < 2000; ++q) {
    const CoordT lo{u(rng), u(rng), u(rng) / 2};
    const CoordT hi{lo.x + q % 7, lo.y + (q / 7) % 7, lo.z + (q / 49) % 5};
    bool expected = false;
    for (const auto & [x, y, z] : set) {
      expected |= x >= lo.x && x <= hi.x && y >= lo.y && y <= hi.y && z >= lo.z && z <= hi.z;
    }
    ASSERT_EQ(snap.anyOccupied(lo, hi), expected) << q;
  }
  for (const auto & c : cells) {EXPECT_TRUE(snap.isOccupied(c));}
  EXPECT_FALSE(snap.isOccupied({100, 100, 100}));
}

TEST(IncrementalMap, SaveAndLoad)
{
  MapOptions opt;
  OccupancyMap map(opt);
  std::mt19937 rng(11);
  for (int i = 0; i < 5; ++i) {map.insert(randomScan(rng, {0.0, 0.0, 2.0}), {0.0, 0.0, 2.0});}
  const auto before = toSet(map.snapshot()->voxels());
  ASSERT_FALSE(before.empty());
  const std::string file = ::testing::TempDir() + "uav_map_test.bonxai";
  map.save(file);

  OccupancyMap loaded(opt);
  loaded.load(file);
  EXPECT_EQ(toSet(loaded.snapshot()->voxels()), before);
  // The free space came back too: a ray through it does not turn it occupied by mistake, and
  // the probabilities continue from where they were.
  const Eigen::Vector3d far(0.0, 0.0, 30.0);
  map.insert({far}, {0.0, 0.0, 2.0});
  loaded.insert({far}, {0.0, 0.0, 2.0});
  EXPECT_EQ(toSet(loaded.snapshot()->voxels()), toSet(map.snapshot()->voxels()));

  MapOptions other = opt;
  other.resolution = 0.1;
  OccupancyMap wrong(other);
  EXPECT_THROW(wrong.load(file), std::runtime_error);
  EXPECT_THROW(wrong.load(file + ".missing"), std::runtime_error);
  std::remove(file.c_str());
}
