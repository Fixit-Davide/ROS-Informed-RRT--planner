// The incremental snapshots: same voxels as Bonxai's own ProbabilisticMap, unchanged chunks
// shared between snapshots, exact deltas, box queries, save / load, the seen layer,
// forgetting far blocks and clearing a box.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "bonxai_map/probabilistic_map.hpp"
#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"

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
    opt.unsee_below_new = 0.0;  // Bonxai's map has no such rule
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

namespace
{

// Every cell Bonxai's own ProbabilisticMap has (it creates a cell for each voxel a ray reaches).
CellSet seenByReference(Bonxai::ProbabilisticMap & ref)
{
  CellSet s;
  ref.grid().forEachCell([&s](const auto &, const CoordT & c) {s.emplace(c.x, c.y, c.z);});
  return s;
}

CellSet seenSet(const OccupancySnapshot & snap)
{
  CellSet s;
  snap.forEachSeenChunk([&s](const ChunkBits & b) {
      for (int z = 0; z < ChunkBits::kSize; ++z) {
        for (int i = 0; i < 64; ++i) {
          if (b.words[z] >> i & 1) {
            s.emplace(b.key.x * 8 + (i & 7), b.key.y * 8 + (i >> 3), b.key.z * 8 + z);
          }
        }
      }
      return true;
    });
  return s;
}

}  // namespace

TEST(IncrementalMap, SeenLayerIsEveryVoxelARayReached)
{
  MapOptions opt;
  opt.min_z = -100.0;
  opt.max_z = 100.0;
  opt.unsee_below_new = 0.0;  // compared with Bonxai's map, which has no such rule
  OccupancyMap map(opt);
  Bonxai::ProbabilisticMap ref(opt.resolution);
  std::mt19937 rng(5);
  MapDelta delta;
  std::shared_ptr<const OccupancySnapshot> snap;
  uav_nav_core::VoxelMapAssembler assembler;
  uint64_t seq = 0;
  for (int scan = 0; scan < 12; ++scan) {
    const Eigen::Vector3d origin(0.4 * scan, 0.0, 2.0);
    const auto pts = randomScan(rng, origin);
    map.insert(pts, origin);
    ref.insertPointCloud(pts, origin, opt.max_range);
    snap = map.snapshot(&delta);
    ASSERT_TRUE(snap->tracksSeen());
    ASSERT_EQ(seenSet(*snap), seenByReference(ref)) << "scan " << scan;
    // The change stream carries the same seen layer.
    uav_nav_msgs::msg::VoxelMapUpdate msg;
    msg.resolution = opt.resolution;
    msg.sequence = ++seq;
    msg.keyframe = scan == 0;
    if (msg.keyframe) {
      uav_nav_core::toCells(snap->voxels(), msg.added);
      uav_nav_core::toSeenChunks(uav_nav_core::seenChunks(*snap), msg.seen_keys, msg.seen_words);
    } else {
      uav_nav_core::toCells(delta.added, msg.added);
      uav_nav_core::toCells(delta.removed, msg.removed);
      uav_nav_core::toSeenChunks(delta.seen, msg.seen_keys, msg.seen_words);
    }
    const auto rebuilt = assembler.apply(msg);
    ASSERT_TRUE(rebuilt);
    ASSERT_EQ(seenSet(*rebuilt->snapshot), seenSet(*snap)) << "scan " << scan;
    ASSERT_EQ(toSet(rebuilt->snapshot->voxels()), toSet(snap->voxels()));
  }
  // allSeen against the set, on boxes around the origin of the scans.
  const CellSet seen = seenSet(*snap);
  std::uniform_int_distribution<int> u(-15, 40), uz(0, 20);
  int all_seen = 0;
  for (int q = 0; q < 1500; ++q) {
    const CoordT lo{u(rng), u(rng) - 25, uz(rng)};
    const CoordT hi{lo.x + q % 5, lo.y + (q / 5) % 5, lo.z + (q / 25) % 4};
    bool expected = true;
    for (int x = lo.x; x <= hi.x && expected; ++x) {
      for (int y = lo.y; y <= hi.y && expected; ++y) {
        for (int z = lo.z; z <= hi.z && expected; ++z) {expected = seen.count({x, y, z}) > 0;}
      }
    }
    all_seen += expected;
    ASSERT_EQ(snap->allSeen(lo, hi), expected) << q;
  }
  EXPECT_GT(all_seen, 50);  // the test covers both answers
  // A snapshot built from a voxel list knows nothing about seen space.
  const OccupancySnapshot plain(opt.resolution, snap->voxels());
  EXPECT_FALSE(plain.tracksSeen());
  EXPECT_FALSE(plain.allSeen({0, 0, 10}, {0, 0, 10}));
}

TEST(IncrementalMap, ForgetsFarBlocksOnly)
{
  MapOptions opt;
  OccupancyMap map(opt);
  // Two walls 40 m apart, scanned from next to each.
  std::vector<Eigen::Vector3d> near_wall, far_wall;
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    for (double z = 1.5; z <= 2.5; z += 0.05) {
      near_wall.emplace_back(3.05, y, z);
      far_wall.emplace_back(43.05, y, z);
    }
  }
  for (int i = 0; i < 3; ++i) {
    map.insert(near_wall, {0.0, 0.0, 2.0});
    map.insert(far_wall, {40.0, 0.0, 2.0});
  }
  const auto before = map.snapshot();
  const size_t mem_before = map.memoryUsage();
  const CoordT near_c{static_cast<int>(std::floor(3.05 / 0.2)), 0, 10};
  const CoordT far_c{static_cast<int>(std::floor(43.05 / 0.2)), 0, 10};
  ASSERT_TRUE(before->isOccupied(near_c));
  ASSERT_TRUE(before->isOccupied(far_c));

  EXPECT_EQ(map.forget({0.0, 0.0, 2.0}, 60.0), 0u);  // everything within 60 m
  EXPECT_EQ(map.snapshot(), before);
  MapDelta delta;
  EXPECT_GT(map.forget({0.0, 0.0, 2.0}, 20.0), 0u);
  const auto after = map.snapshot(&delta);
  EXPECT_TRUE(after->isOccupied(near_c));
  EXPECT_FALSE(after->isOccupied(far_c));
  EXPECT_FALSE(after->isSeen({far_c.x - 5, 0, 10}));
  EXPECT_TRUE(after->isSeen({near_c.x - 5, 0, 10}));
  EXPECT_LT(map.memoryUsage(), mem_before);
  EXPECT_FALSE(delta.removed.empty());
  EXPECT_TRUE(delta.added.empty());
  for (const auto & c : delta.removed) {EXPECT_GT(c.x * 0.2, 20.0);}
  // The snapshot taken before is unchanged.
  EXPECT_TRUE(before->isOccupied(far_c));
  // Mapping there again works as on a fresh map.
  for (int i = 0; i < 3; ++i) {map.insert(far_wall, {40.0, 0.0, 2.0});}
  EXPECT_TRUE(map.snapshot()->isOccupied(far_c));
}

TEST(IncrementalMap, ClearBoxForgetsOccupiedVoxelsUntilTheNextHit)
{
  MapOptions opt;
  OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> object, wall;
  for (double x = -0.3; x <= 0.3; x += 0.05) {
    for (double z = 1.0; z <= 2.0; z += 0.05) {object.emplace_back(5.0 + x, 0.0, z);}
  }
  for (double y = -2.0; y <= 2.0; y += 0.05) {
    for (double z = 1.0; z <= 2.0; z += 0.05) {wall.emplace_back(8.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {
    map.insert(object, {0.0, 0.0, 1.5});
    map.insert(wall, {0.0, 0.0, 1.5});
  }
  const auto s1 = map.snapshot();
  const CoordT obj_c{25, 0, 7}, wall_c{40, 0, 7};
  ASSERT_TRUE(s1->isOccupied(obj_c));
  ASSERT_TRUE(s1->isOccupied(wall_c));
  EXPECT_GT(map.clearBox({4.5, -0.5, 0.8}, {5.5, 0.5, 2.2}), 0u);
  const auto s2 = map.snapshot();
  EXPECT_FALSE(s2->isOccupied(obj_c));
  EXPECT_TRUE(s2->isOccupied(wall_c));
  EXPECT_FALSE(s2->isSeen(obj_c));  // unexplored again: not known to be free
  // One hit is enough to map it again.
  map.insert(object, {0.0, 0.0, 1.5});
  EXPECT_TRUE(map.snapshot()->isOccupied(obj_c));
}

TEST(CollisionWorldObstacles, BoxesBlockAndKnownFreeNeedsSeenSpace)
{
  MapOptions opt;
  OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> wall;
  for (double y = -3.0; y <= 3.0; y += 0.05) {
    for (double z = 0.5; z <= 3.5; z += 0.05) {wall.emplace_back(6.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(wall, {0.0, 0.0, 2.0});}
  const auto snap = map.snapshot();
  const Eigen::Vector3d box(0.6, 0.6, 0.4);
  const uav_nav_core::CollisionWorld plain(snap, box);
  const uav_nav_core::CollisionWorld with_obstacle(
    snap, box, {Eigen::AlignedBox3d(Eigen::Vector3d(2.0, -0.5, 1.0), Eigen::Vector3d(3.0, 0.5, 3.0))});
  EXPECT_TRUE(plain.isFree({2.5, 0.0, 2.0}));
  EXPECT_FALSE(with_obstacle.isFree({2.5, 0.0, 2.0}));
  EXPECT_TRUE(with_obstacle.isFree({2.5, 0.9, 2.0}));   // beside it (0.6 m box: 0.3 m half)
  EXPECT_FALSE(with_obstacle.isFree({2.5, 0.75, 2.0}));
  EXPECT_FALSE(with_obstacle.isSegmentFree({0.0, 0.0, 2.0}, {4.0, 0.0, 2.0}, 0.1));
  EXPECT_NEAR(with_obstacle.clearance({0.0, 0.0, 2.0}), 1.7, 1e-9);
  EXPECT_TRUE(with_obstacle.hasMap());
  // Free and seen: between the drone and the wall. Free but never seen: behind the wall.
  EXPECT_TRUE(plain.isKnownFree({3.0, 0.0, 2.0}));
  EXPECT_TRUE(plain.isFree({9.0, 0.0, 2.0}));
  EXPECT_FALSE(plain.isKnownFree({9.0, 0.0, 2.0}));
  // No obstacle box at all with only boxes and no map: free everywhere else.
  const uav_nav_core::CollisionWorld boxes_only(
    nullptr, box, {Eigen::AlignedBox3d(Eigen::Vector3d(2.0, -0.5, 1.0), Eigen::Vector3d(3.0, 0.5, 3.0))});
  EXPECT_FALSE(boxes_only.isFree({2.5, 0.0, 2.0}));
  EXPECT_TRUE(boxes_only.isFree({-2.5, 0.0, 2.0}));
  EXPECT_FALSE(boxes_only.isKnownFree({-2.5, 0.0, 2.0}));
}

TEST(DynamicObstacles, SweptBoxesFollowTheVelocity)
{
  uav_nav_core::DynamicObstacle o;
  o.position = {1.0, 2.0, 1.0};
  o.velocity = {1.0, 0.0, 0.0};
  o.size = {0.6, 0.6, 1.8};
  const auto boxes = uav_nav_core::sweptBoxes({o}, 0.5, 2.0, 0.1);
  ASSERT_EQ(boxes.size(), 1u);
  EXPECT_TRUE(boxes[0].min().isApprox(Eigen::Vector3d(1.5 - 0.4, 2.0 - 0.4, 1.0 - 1.0)));
  EXPECT_TRUE(boxes[0].max().isApprox(Eigen::Vector3d(3.5 + 0.4, 2.0 + 0.4, 1.0 + 1.0)));
}

TEST(DynamicObstacles, SweptBoxesReachDownToTheGround)
{
  // Only the top of a person was seen (z 1.0 .. 1.6): the box goes down to the ground, so no
  // path passes under it. A box already below the ground level is left as it is.
  uav_nav_core::DynamicObstacle o;
  o.position = {5.0, 0.0, 1.3};
  o.size = {0.6, 0.6, 0.6};
  const auto boxes = uav_nav_core::sweptBoxes({o}, 0.0, 1.0, 0.1, 0.0);
  ASSERT_EQ(boxes.size(), 1u);
  EXPECT_DOUBLE_EQ(boxes[0].min().z(), 0.0);
  EXPECT_NEAR(boxes[0].max().z(), 1.7, 1e-9);
  const auto as_seen = uav_nav_core::sweptBoxes({o}, 0.0, 1.0, 0.1);  // default: no ground
  EXPECT_NEAR(as_seen[0].min().z(), 0.9, 1e-9);
  const auto deep = uav_nav_core::sweptBoxes({o}, 0.0, 1.0, 0.1, 2.0);
  EXPECT_NEAR(deep[0].min().z(), 0.9, 1e-9);
  // In the collision world: under the seen part is blocked, above it is free.
  uav_nav_core::CollisionWorld w(nullptr, Eigen::Vector3d(0.9, 0.9, 0.6), boxes);
  EXPECT_FALSE(w.isFree({5.0, 0.0, 0.6}));
  EXPECT_TRUE(w.isFree({5.0, 0.0, 2.1}));
}

TEST(IncrementalMap, RaysToTheGroundClearWhatWasThere)
{
  // A person-sized object mapped from 2 m up, then gone: the lidar now sees the ground behind
  // where it stood. The ground (below min_z) is not mapped, but the rays to it clear the space.
  MapOptions opt;  // min_z 0.3
  OccupancyMap map(opt);
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  std::vector<Eigen::Vector3d> person, ground;
  for (double y = -0.3; y <= 0.3; y += 0.05) {
    for (double z = 0.4; z <= 1.7; z += 0.05) {person.emplace_back(4.0, y, z);}
  }
  for (double x = 4.0; x <= 12.0; x += 0.05) {
    for (double y = -0.5; y <= 0.5; y += 0.05) {ground.emplace_back(x, y, 0.0);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(person, eye);}
  const CoordT c{20, 0, 4};  // (4.0, 0, 0.8 m)
  ASSERT_TRUE(map.snapshot()->isOccupied(c));
  const size_t before = map.snapshot()->size();
  // Three hits, then one miss per scan: 7 scans to clear (log-odds +0.85 each, -0.41 each).
  for (int i = 0; i < 10; ++i) {EXPECT_EQ(map.insert(ground, eye), 0u);}
  const auto snap = map.snapshot();
  EXPECT_FALSE(snap->isOccupied(c));
  // Only its top is left: the rays to the ground through it end beyond the 12 m of ground.
  // The ground itself is not mapped.
  for (const auto & v : snap->voxels()) {EXPECT_GE(v.z, 7) << v.x << " " << v.y << " " << v.z;}
  EXPECT_LT(snap->size(), before / 3);
  EXPECT_TRUE(snap->isSeen({30, 0, 2}));  // seen free down to the band (6 m, 0.5 m)
  EXPECT_FALSE(snap->isSeen({30, 0, 0}));  // nothing below it
  // Off: the old behaviour, the object stays.
  opt.clear_to_band = false;
  OccupancyMap old_map(opt);
  for (int i = 0; i < 3; ++i) {old_map.insert(person, eye);}
  for (int i = 0; i < 10; ++i) {old_map.insert(ground, eye);}
  EXPECT_TRUE(old_map.snapshot()->isOccupied(c));
}
