// The tracker: a box walking through space the map has seen free is found moving and its
// points flagged; static objects are not, also when the drone circles them and sees other
// faces; walls are never tracked; lost tracks are dropped.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "uav_nav_core/occupancy_map.hpp"
#include "uav_perception/obstacle_tracker.hpp"

using uav_perception::ObstacleTracker;
using uav_perception::TrackerOptions;

namespace
{

// The faces of an axis-aligned box that a sensor at `eye` sees (points every 5 cm).
void visibleFaces(
  const Eigen::Vector3d & centre, const Eigen::Vector3d & size, const Eigen::Vector3d & eye,
  std::vector<Eigen::Vector3d> & out)
{
  const Eigen::Vector3d h = 0.5 * size;
  for (int axis = 0; axis < 2; ++axis) {
    for (int sign : {-1, 1}) {
      const double face = centre[axis] + sign * h[axis];
      if ((eye[axis] - face) * sign <= 0) {continue;}  // facing away
      const int u = 1 - axis;
      for (double a = -h[u]; a <= h[u] + 1e-9; a += 0.05) {
        for (double z = -h.z(); z <= h.z() + 1e-9; z += 0.05) {
          Eigen::Vector3d p = centre;
          p[axis] = face;
          p[u] += a;
          p.z() += z;
          out.push_back(p);
        }
      }
    }
  }
}

// A map of an empty field the drone has scanned from `eye`: everything around is seen free.
std::shared_ptr<const uav_nav_core::OccupancySnapshot> emptyFieldMap(const Eigen::Vector3d & eye)
{
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> far;
  for (int i = 0; i < 1500; ++i) {
    const double az = 2.0 * M_PI * i / 1500.0;
    for (double el = -0.6; el <= 0.1; el += 0.025) {
      far.push_back(eye + 25.0 * Eigen::Vector3d(std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el)));
    }
  }
  map.insert(far, eye);
  return map.snapshot();
}

}  // namespace

TEST(ObstacleTracker, WalkingBoxIsMovingAndItsPointsFlagged)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.5, 0.5, 1.6);
  std::vector<uint8_t> flags;
  std::vector<Eigen::Vector3d> pts;
  double worst = 0.0;
  // From y = -3 to +3 in front of the sensor: the faces in view change halfway.
  for (int k = 0; k < 60; ++k) {
    const double t = 0.1 * k;
    const Eigen::Vector3d person(6.0, -3.0 + 1.0 * t, 1.1);  // 1 m/s along y
    pts.clear();
    visibleFaces(person, size, eye, pts);
    flags = tracker.update(t, pts, eye, map);
    // Once it has settled, the velocity stays close while the faces in view change.
    if (k >= 10 && !tracker.tracks().empty()) {
      worst = std::max(worst, (tracker.tracks()[0].velocity - Eigen::Vector3d(0.0, 1.0, 0.0)).norm());
    }
  }
  EXPECT_LT(worst, 0.3);
  const auto moving = tracker.moving();
  ASSERT_EQ(moving.size(), 1u);
  EXPECT_NEAR(moving[0].velocity.y(), 1.0, 0.15);
  EXPECT_NEAR(moving[0].velocity.x(), 0.0, 0.15);
  EXPECT_NEAR(moving[0].centre.y(), -3.0 + 5.9, 0.1);
  EXPECT_NEAR(moving[0].centre.x(), 6.0, 0.1);
  EXPECT_NEAR(moving[0].size.x(), 0.5, 0.06);
  size_t flagged = 0;
  for (const auto f : flags) {flagged += f;}
  EXPECT_EQ(flagged, pts.size());
  // Its trail reaches back about trail_time.
  const auto trail = moving[0].trailBox();
  EXPECT_LT(trail.min().y(), -3.0 + 5.9 - 1.5);
}

TEST(ObstacleTracker, StaticObjectsSeenFromAroundAreNotMoving)
{
  // A crate and a pillar, seen while the drone circles them: the visible faces change, so the
  // centroids slide, but nothing stands in space seen free.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  ObstacleTracker tracker;
  const Eigen::Vector3d crate(5.0, 0.0, 1.0), crate_size(1.5, 1.5, 1.5);
  const Eigen::Vector3d pillar(-4.0, 3.0, 2.5), pillar_size(0.6, 0.6, 5.0);
  TrackerOptions o;
  for (int k = 0; k < 80; ++k) {
    const double t = 0.1 * k;
    const double a = 0.08 * k;
    const Eigen::Vector3d eye(8.0 * std::cos(a), 8.0 * std::sin(a), 2.0);
    std::vector<Eigen::Vector3d> pts;
    visibleFaces(crate, crate_size, eye, pts);
    visibleFaces(pillar, pillar_size, eye, pts);
    tracker.update(t, pts, eye, map.snapshot());
    map.insert(pts, eye);  // the map server maps the static scan
  }
  EXPECT_TRUE(tracker.moving().empty());
  EXPECT_GE(tracker.tracks().size(), 1u);  // they are tracked, just not moving
}

TEST(ObstacleTracker, WallsAreNotTrackedAndLostTracksAreDropped)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  std::vector<Eigen::Vector3d> wall;
  visibleFaces({5.0, 0.0, 2.5}, {0.3, 10.0, 5.0}, eye, wall);
  for (int k = 0; k < 5; ++k) {tracker.update(0.1 * k, wall, eye, map);}
  EXPECT_TRUE(tracker.tracks().empty());
  ASSERT_FALSE(tracker.clusters().empty());
  EXPECT_FALSE(tracker.clusters()[0].trackable);

  std::vector<Eigen::Vector3d> box;
  visibleFaces({3.0, 3.0, 1.0}, {0.5, 0.5, 1.0}, eye, box);
  tracker.update(1.0, box, eye, map);
  EXPECT_EQ(tracker.tracks().size(), 1u);
  tracker.update(1.5, {}, eye, map);
  EXPECT_EQ(tracker.tracks().size(), 1u);
  tracker.update(2.1, {}, eye, map);  // max_missed_time 1 s
  EXPECT_TRUE(tracker.tracks().empty());
}

TEST(ObstacleTracker, MovingTracksCoastOutOfView)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  for (int k = 0; k < 20; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  // Out of view for 1.5 s: still there, where it should be by now.
  for (int k = 20; k < 35; ++k) {tracker.update(0.1 * k, {}, eye, map);}
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_NEAR(tracker.moving()[0].predicted(3.4).y(), -3.0 + 3.4, 0.25);
  // Gone after coast_time.
  tracker.update(4.5, {}, eye, map);
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, PointsJustAboveAWallTopAreNotInFreeSpace)
{
  // The top of a wall seen from above, its visible part sliding: the points sit in the voxel
  // just above the top, which rays grazing over the wall had seen free.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  std::vector<Eigen::Vector3d> top, grazing;
  for (double x = 7.9; x <= 8.2; x += 0.05) {
    for (double y = -0.6; y <= 0.6; y += 0.05) {top.emplace_back(x, y, 3.95);}
  }
  for (double y = -2.0; y <= 2.0; y += 0.05) {
    for (double z = 4.05; z <= 4.35; z += 0.05) {grazing.emplace_back(16.0, y, z);}
  }
  const Eigen::Vector3d low(0.0, 0.0, 4.2), high(0.0, 0.0, 5.0);
  for (int i = 0; i < 3; ++i) {
    map.insert(top, high);
    map.insert(grazing, low);  // rays over the top: free above it
  }
  ObstacleTracker tracker;
  for (int k = 0; k < 40; ++k) {
    std::vector<Eigen::Vector3d> pts;
    for (const auto & p : top) {pts.push_back(p + Eigen::Vector3d(0.0, 0.05 * k, 0.12));}
    tracker.update(0.1 * k, pts, high, map.snapshot());
  }
  // The voxel above the top was seen free (what the 4-neighbour test alone would accept).
  const auto snap = map.snapshot();
  ASSERT_TRUE(snap->isSeen({40, 0, 20}) && !snap->isOccupied({40, 0, 20}));
  ASSERT_TRUE(snap->isOccupied({40, 0, 19}));
  ASSERT_FALSE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, WithoutAMapNothingIsConfirmed)
{
  ObstacleTracker tracker;
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  for (int k = 0; k < 30; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, nullptr);
  }
  EXPECT_TRUE(tracker.moving().empty());
  EXPECT_EQ(tracker.tracks().size(), 1u);
}

TEST(ObstacleTracker, WallPiecePushedOffItsFaceIsNotMoving)
{
  // A 1.2 m wide piece of wall is mapped; later scans show its visible part sliding sideways
  // (the drone moves) and, from pose jitter, a voxel in front of its face, in seen free space.
  uav_nav_core::MapOptions opt;
  opt.min_z = -10.0;
  uav_nav_core::OccupancyMap map(opt);
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  std::vector<Eigen::Vector3d> wall;
  for (double y = -0.6; y <= 0.6; y += 0.05) {
    for (double z = 1.0; z <= 3.0; z += 0.05) {wall.emplace_back(8.05, y, z);}
  }
  for (int i = 0; i < 3; ++i) {map.insert(wall, eye);}
  ObstacleTracker tracker;
  for (int k = 0; k < 40; ++k) {
    std::vector<Eigen::Vector3d> pts;
    const double shift = 0.05 * k;  // the visible part slides at 0.5 m/s
    for (const auto & p : wall) {
      pts.push_back(p + Eigen::Vector3d(-0.15, shift, 0.0));
    }
    tracker.update(0.1 * k, pts, eye, map.snapshot());
  }
  ASSERT_FALSE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.moving().empty());
}

TEST(ObstacleTracker, TrackBornOnAnEmptyMapIsStillConfirmed)
{
  // The map is reset at takeoff: a person already walking is first tracked on an empty map,
  // and must be recognised once the map has seen the space it walks into.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto empty = std::make_shared<const uav_nav_core::OccupancySnapshot>(0.2, true);
  const auto field = emptyFieldMap(eye);
  ObstacleTracker tracker;
  for (int k = 0; k < 60; ++k) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + 0.1 * k, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(0.1 * k, pts, eye, k < 10 ? empty : field);
    if (k == 20) {EXPECT_TRUE(tracker.moving().empty());}  // the field map is not 2 s old yet
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_EQ(tracker.tracks().size(), 1u);  // the same track all along
}

namespace
{

// The walking box of the first test, tracked until it is moving; returns the time reached.
double walkUntilMoving(
  ObstacleTracker & tracker, const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map,
  const Eigen::Vector3d & eye, double x, double speed)
{
  double t = 0.0;
  for (int k = 0; k < 30; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({x, -4.0 + speed * t, 0.95}, {0.5, 0.5, 1.7}, eye, pts);
    tracker.update(t, pts, eye, map);
  }
  return t;
}

}  // namespace

TEST(ObstacleTracker, PartialViewsDoNotMoveTheEstimate)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 6.0, 1.0);
  ASSERT_EQ(tracker.moving().size(), 1u);
  const Eigen::Vector3d v0 = tracker.moving()[0].velocity;
  // Now only its top 0.4 m is in view, and those points sit off its centre.
  for (int k = 0; k < 10; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -4.0 + t, 0.95}, {0.5, 0.5, 1.7}, eye, pts);
    std::vector<Eigen::Vector3d> top;
    for (const auto & p : pts) {
      if (p.z() > 1.4) {top.push_back(p + Eigen::Vector3d(0.6, 0.0, 0.0));}
    }
    tracker.update(t, top, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  EXPECT_LT((tracker.moving()[0].velocity - v0).norm(), 1e-9);
  EXPECT_EQ(tracker.moving()[0].partial_views, 10);
}

TEST(ObstacleTracker, PeopleHiddenBelowTheViewAreKeptLonger)
{
  // Sensor 3 m up: a 1.7 m tall box closer than ~4.6 m horizontally is below its 15 deg view.
  const Eigen::Vector3d eye(0.0, 0.0, 3.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = walkUntilMoving(tracker, map, eye, 1.0, 0.5);  // ends near (1, -2.5)
  ASSERT_EQ(tracker.moving().size(), 1u);
  ASSERT_TRUE(tracker.hiddenBelowView(tracker.moving()[0], t, eye));
  // Out of view for 3.5 s (more than coast_time): still there, predicted under the sensor.
  for (int k = 0; k < 35; ++k, t += 0.1) {tracker.update(t, {}, eye, map);}
  ASSERT_EQ(tracker.moving().size(), 1u);
  // Seen from far above it would not be hidden: dropped after coast_time.
  ObstacleTracker far_tracker;
  const Eigen::Vector3d low(0.0, 0.0, 2.0);
  double t2 = walkUntilMoving(far_tracker, emptyFieldMap(low), low, 9.0, 0.5);
  ASSERT_EQ(far_tracker.moving().size(), 1u);
  EXPECT_FALSE(far_tracker.hiddenBelowView(far_tracker.moving()[0], t2, low));
  for (int k = 0; k < 35; ++k, t2 += 0.1) {far_tracker.update(t2, {}, low, map);}
  EXPECT_TRUE(far_tracker.moving().empty());
}

TEST(ObstacleTracker, UnsteadyScansDoNotVote)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = 0.0;
  for (int k = 0; k < 40; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map, false);  // the drone turns fast all along
  }
  EXPECT_TRUE(tracker.moving().empty());
  for (int k = 0; k < 4; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map, true);
  }
  EXPECT_EQ(tracker.moving().size(), 1u);
}

TEST(ObstacleTracker, AFailedScanTakesOneVoteAway)
{
  using uav_perception::nextVotes;
  // Pass, pass, fail, pass, pass: 3 votes (a reset on the failure would leave 2).
  int v = 0;
  for (bool pass : {true, true, false, true, true}) {v = nextVotes(v, pass, true);}
  EXPECT_EQ(v, 3);
  // A static surface that passes once in a while stays near 0.
  v = 0;
  for (int k = 0; k < 30; ++k) {v = nextVotes(v, k % 3 == 0, true);}
  EXPECT_LE(v, 1);
  EXPECT_EQ(nextVotes(0, false, true), 0);
  // Unsteady scans change nothing.
  EXPECT_EQ(nextVotes(2, false, false), 2);
  EXPECT_EQ(nextVotes(2, true, false), 2);
}

TEST(ObstacleTracker, OtherSensorsPointsInMovingObjectsAreFlagged)
{
  // A walking box found moving from the lidar; points of the depth camera's scan inside its
  // box (where it is predicted, plus the margin) are flagged, the ground and a wall are not.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  double t = 0.0;
  for (int k = 0; k < 40; ++k, t += 0.1) {
    std::vector<Eigen::Vector3d> pts;
    visibleFaces({6.0, -3.0 + t, 1.1}, {0.5, 0.5, 1.6}, eye, pts);
    tracker.update(t, pts, eye, map);
  }
  ASSERT_EQ(tracker.moving().size(), 1u);
  const double t_cam = t + 0.05;  // between two lidar scans: where it is predicted then
  const double y = -3.0 + t_cam;
  const std::vector<Eigen::Vector3d> cam = {
    {5.8, y, 1.0}, {6.0, y + 0.2, 1.7},  // on the person
    {6.0, y + 0.4, 1.0},                 // just beside: within the 0.2 m margin
    {6.0, y, 0.0}, {9.0, 0.0, 1.0}, {6.0, y + 1.5, 1.0}};  // ground, a wall, farther along
  const auto flags = tracker.inMovingObjects(cam, t_cam, 0.2);
  ASSERT_EQ(flags.size(), cam.size());
  EXPECT_EQ(flags[0], 1);
  EXPECT_EQ(flags[1], 1);
  EXPECT_EQ(flags[2], 1);
  EXPECT_EQ(flags[3], 0);
  EXPECT_EQ(flags[4], 0);
  EXPECT_EQ(flags[5], 0);
  // Nothing moving: nothing flagged.
  ObstacleTracker empty;
  const auto none = empty.inMovingObjects(cam, t_cam, 0.2);
  EXPECT_EQ(std::count(none.begin(), none.end(), 1), 0);
}

namespace
{

// A box moving at 1 m/s along y, `range` m in front of a sensor at z = 2, for 3 s; `under`
// adds a post below it (something standing under it). The track's floating flag at the end.
bool floatingAfterFlight(
  double range, const Eigen::Vector3d & size, double centre_z, bool under = false,
  double cut_below = -100.0)
{
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  std::vector<Eigen::Vector3d> pts;
  for (int k = 0; k < 30; ++k) {
    const double t = 0.1 * k;
    const Eigen::Vector3d c(range, -1.5 + t, centre_z);
    pts.clear();
    visibleFaces(c, size, eye, pts);
    if (under) {
      // A post from the ground to 0.3 m under the box.
      const double top = c.z() - 0.5 * size.z() - 0.3;
      visibleFaces(Eigen::Vector3d(c.x(), c.y(), 0.5 * (0.3 + top)), {0.3, 0.3, top - 0.3}, eye, pts);
    }
    // The lidar's view cut: no points below cut_below (the lower edge up close).
    pts.erase(
      std::remove_if(pts.begin(), pts.end(), [&](const Eigen::Vector3d & p) {return p.z() < cut_below;}),
      pts.end());
    tracker.update(t, pts, eye, map);
  }
  for (const auto & tr : tracker.tracks()) {
    if (tr.floating) {return true;}
  }
  return false;
}

}  // namespace

TEST(ObstacleTracker, AnObjectFlyingWithNothingUnderItIsFloating)
{
  // A 0.6 m ball-sized box at 2.2 m, 10 m away: the view reaches the ground there, empty.
  EXPECT_TRUE(floatingAfterFlight(10.0, {0.6, 0.6, 0.6}, 2.2));
  // A person (from the ground up): not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.5, 0.5, 1.6}, 1.1));
  // The same flying box with a post under it: not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.6, 0.6, 0.6}, 2.2, true));
  // Too low to fly under (bottom under floating_clearance): not floating.
  EXPECT_FALSE(floatingAfterFlight(10.0, {0.6, 0.6, 0.4}, 1.0));
}

TEST(ObstacleTracker, AStrayPointUnderAFlyingObjectDoesNotGroundIt)
{
  // The ball-sized box flying at 2.2 m, 10 m away. One scan with a point under it (noise, a
  // bird) leaves it flying; floating_confirm scans in a row with something under it do not.
  const Eigen::Vector3d eye(0.0, 0.0, 2.0);
  const auto map = emptyFieldMap(eye);
  ObstacleTracker tracker;
  const Eigen::Vector3d size(0.6, 0.6, 0.6);
  auto scan = [&](int k, bool under) {
      const double t = 0.1 * k;
      const Eigen::Vector3d c(10.0, -1.5 + t, 2.2);
      std::vector<Eigen::Vector3d> pts;
      visibleFaces(c, size, eye, pts);
      if (under) {
        // A post from the ground to 0.6 m under the box (not one cluster with it).
        const double top = c.z() - 0.5 * size.z() - 0.6;
        visibleFaces(Eigen::Vector3d(c.x(), c.y(), 0.5 * (0.3 + top)), {0.3, 0.3, top - 0.3}, eye, pts);
      }
      tracker.update(t, pts, eye, map);
    };
  auto floating = [&]() {
      for (const auto & tr : tracker.tracks()) {
        if (tr.floating) {return true;}
      }
      return false;
    };
  int k = 0;
  for (; k < 20; ++k) {scan(k, false);}
  ASSERT_TRUE(floating());
  scan(k++, true);
  EXPECT_TRUE(floating());  // one scan: still flying
  for (int i = 0; i < 2; ++i) {scan(k++, false);}
  scan(k++, true);
  scan(k++, true);
  EXPECT_TRUE(floating());  // two in a row: still flying
  scan(k++, true);
  EXPECT_FALSE(floating());  // three (floating_confirm) in a row: from the ground up
}

TEST(ObstacleTracker, AnObjectOutOfViewIsPublishedFromWhereItWasLastSeen)
{
  uav_perception::Track tr;
  tr.centre = {5.0, 0.0, 2.0};
  tr.size = {0.6, 0.6, 0.6};
  tr.velocity = {0.0, 1.5, 0.3};
  tr.last_time = 10.0;
  // Seen now: its box and velocity, the 0.3 m/s vertical speed taken as 0.
  auto p = uav_perception::publishedObstacle(tr, 10.0, 0.5, 0.5);
  EXPECT_LT((p.centre - tr.centre).norm(), 1e-9);
  EXPECT_LT((p.size - tr.size).norm(), 1e-9);
  EXPECT_LT((p.velocity - Eigen::Vector3d(0.0, 1.5, 0.0)).norm(), 1e-9);
  // Unseen for 1 s: from y -0.3 (last seen) to 1.8 (predicted), grown by 0.5 * 1.5 * 1 m per
  // side horizontally; height as it was (no vertical speed).
  p = uav_perception::publishedObstacle(tr, 11.0, 0.5, 0.5);
  const Eigen::AlignedBox3d box(p.centre - 0.5 * p.size, p.centre + 0.5 * p.size);
  EXPECT_NEAR(box.min().y(), -0.3 - 0.75, 1e-9);
  EXPECT_NEAR(box.max().y(), 1.8 + 0.75, 1e-9);
  EXPECT_NEAR(box.min().x(), 4.7 - 0.75, 1e-9);
  EXPECT_NEAR(box.min().z(), 1.7, 1e-9);
  EXPECT_NEAR(box.max().z(), 2.3, 1e-9);
  // A vertical speed above the dead band is kept, and the box reaches up to where it goes.
  tr.velocity.z() = 0.8;
  p = uav_perception::publishedObstacle(tr, 11.0, 0.5, 0.5);
  EXPECT_NEAR(p.velocity.z(), 0.8, 1e-9);
  EXPECT_NEAR(p.centre.z() + 0.5 * p.size.z(), 2.3 + 0.8, 1e-9);
}

TEST(ObstacleTracker, ThePartOfAPersonAboveTheViewIsNotFloating)
{
  // 3 m away the lower edge of the view is at 2 - 3 tan(15 deg) = 1.2 m: only the top of a
  // person is seen, from there up, and it ends at the edge of the view: it cannot tell.
  const double edge = 2.0 - 2.75 * std::tan(0.2618);
  EXPECT_FALSE(floatingAfterFlight(3.0, {0.5, 0.5, 1.8}, 0.9, false, edge));
}
