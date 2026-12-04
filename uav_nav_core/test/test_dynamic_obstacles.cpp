// Moving-object boxes reach down to the ground unless the object is floating; moving objects
// checked in time.
#include <gtest/gtest.h>

#include <tuple>
#include <vector>

#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/dynamic_obstacles.hpp"

using uav_nav_core::DynamicObstacle;

TEST(SweptBoxes, ReachTheGroundUnlessFloating)
{
  DynamicObstacle o;
  o.position = {5.0, 0.0, 2.2};
  o.velocity = {0.0, 1.0, 0.0};
  o.size = {0.6, 0.6, 0.6};
  auto boxes = uav_nav_core::sweptBoxes({o}, 0.0, 2.0, 0.1, 0.0);
  ASSERT_EQ(boxes.size(), 1u);
  EXPECT_DOUBLE_EQ(boxes[0].min().z(), 0.0);
  EXPECT_NEAR(boxes[0].max().y(), 2.4, 1e-9);  // swept 2 m along y, + 0.3 + 0.1
  o.floating = true;
  boxes = uav_nav_core::sweptBoxes({o}, 0.0, 2.0, 0.1, 0.0);
  EXPECT_NEAR(boxes[0].min().z(), 1.8, 1e-9);  // 2.2 - 0.3 - 0.1
  EXPECT_NEAR(boxes[0].max().z(), 2.6, 1e-9);
}

// Moving objects checked in time: a point meets an object only while the vehicle may be there.
namespace
{

// mixed_field's flyer: a 0.7 m ball, the 0.1 m margin, at 1.5 m/s.
DynamicObstacle ball(const Eigen::Vector3d & at, const Eigen::Vector3d & velocity)
{
  DynamicObstacle o;
  o.position = at;
  o.velocity = velocity;
  o.size = {0.7, 0.7, 0.7};
  o.floating = true;
  return o;
}

uav_nav_core::MovingObjects moving(const std::vector<DynamicObstacle> & objects)
{
  uav_nav_core::MovingObjects m;
  m.objects = objects;
  m.horizon = 2.0;
  m.margin = 0.1;
  m.ground_z = 0.0;
  return m;  // arrival: 1.5 m/s at the fastest, 0.75 m/s at the slowest, 0.5 s slack
}

const Eigen::Vector3d kBox(0.9, 0.9, 0.6);

}  // namespace

TEST(Arrival, WindowFromTheFastestToTheSlowestSpeed)
{
  const uav_nav_core::Arrival a;
  auto [from, to] = a.window(3.0);
  EXPECT_NEAR(from, 1.5, 1e-12);  // 3 / 1.5 - 0.5
  EXPECT_NEAR(to, 4.5, 1e-12);    // 3 / 0.75 + 0.5
  std::tie(from, to) = a.window(0.0);
  EXPECT_NEAR(from, 0.0, 1e-12);
  EXPECT_NEAR(to, 0.5, 1e-12);
}

TEST(MovingObjects, ABallGoneBeforeTheVehicleGetsThereDoesNotBlock)
{
  // The ball crosses the way 6 m ahead within the next second; the vehicle needs 3.5 s at
  // least to get there. The swept box blocked that point; in time it is free.
  const auto m = moving({ball({6.0, -1.0, 1.2}, {0.0, 1.5, 0.0})});
  uav_nav_core::CollisionWorld timed(nullptr, kBox);
  timed.setMoving(m);
  EXPECT_TRUE(timed.isFree({6.0, 0.0, 1.2}));
  const uav_nav_core::CollisionWorld swept(
    nullptr, kBox, uav_nav_core::sweptBoxes(m.objects, 0.0, 2.0, 0.1, 0.0));
  EXPECT_FALSE(swept.isFree({6.0, 0.0, 1.2}));
  // Along a longer way to it (the controller's arc length), the same.
  EXPECT_TRUE(timed.isFreeAt({6.0, 0.0, 1.2}, 8.0));
}

TEST(MovingObjects, ABallComingAtTheVehicleBlocksWhereTheyMeet)
{
  // Head on from 4 m at 1.5 m/s: they meet about 2 m ahead.
  uav_nav_core::CollisionWorld w(nullptr, kBox);
  w.setMoving(moving({ball({4.0, 0.0, 1.2}, {-1.5, 0.0, 0.0})}));
  EXPECT_FALSE(w.isFree({2.0, 0.0, 1.2}));
  EXPECT_FALSE(w.isFree({1.0, 0.0, 1.2}));
  // Where the vehicle starts it is not there yet (it is, 0.5 s from now, 3.25 m away).
  EXPECT_TRUE(w.isFree({0.0, 0.0, 1.2}));
  // Aside of its line, free.
  EXPECT_TRUE(w.isFree({2.0, 1.5, 1.2}));
  // Not flying: it reaches down to the ground, so not under it either.
  auto m = moving({ball({4.0, 0.0, 2.2}, {-1.5, 0.0, 0.0})});
  m.objects[0].floating = false;
  w.setMoving(m);
  EXPECT_FALSE(w.isFree({2.0, 0.0, 1.0}));
  EXPECT_TRUE(w.isStaticFree({2.0, 0.0, 1.0}));
}

TEST(MovingObjects, BeyondTheHorizonNothingIsPredicted)
{
  // 9 m ahead: at least 5.5 s away, past the 2 s horizon. Checked again when closer.
  uav_nav_core::CollisionWorld w(nullptr, kBox);
  w.setMoving(moving({ball({9.0, 0.0, 1.2}, {0.0, 0.0, 0.0})}));
  EXPECT_TRUE(w.isFree({9.0, 0.0, 1.2}));
  EXPECT_FALSE(w.isFreeAt({9.0, 0.0, 1.2}, 2.0));
  // The world for a larger box keeps them.
  EXPECT_FALSE(w.withBoxSize({1.5, 1.5, 1.5}).isFreeAt({9.0, 0.0, 1.2}, 2.0));
}

TEST(MovingObjects, ObjectsTheVehicleStartsInAreLeftOut)
{
  // A ball crossing 0.6 m beside the start, and one 5 m ahead coming at the vehicle.
  auto m = moving({ball({0.0, 0.6, 1.2}, {0.0, -1.5, 0.0}), ball({5.0, 0.0, 1.2}, {-1.5, 0.0, 0.0})});
  m.origin = {0.0, 0.0, 1.2};
  {
    // With both, the start is not free: no way out of it.
    uav_nav_core::CollisionWorld w(nullptr, kBox);
    w.setMoving(m);
    EXPECT_FALSE(w.isFree({0.0, 0.0, 1.2}));
  }
  EXPECT_EQ(m.dropCovering({0.0, 0.0, 1.2}, kBox), 1u);
  ASSERT_EQ(m.objects.size(), 1u);
  EXPECT_NEAR(m.objects[0].position.x(), 5.0, 1e-9);
  uav_nav_core::CollisionWorld w(nullptr, kBox);
  w.setMoving(m);
  EXPECT_TRUE(w.isFree({0.0, 0.0, 1.2}));
  // The other one still blocks where they meet.
  EXPECT_FALSE(w.isFree({2.5, 0.0, 1.2}));
  // Nothing at the start: nothing left out.
  EXPECT_EQ(m.dropCovering({0.0, 0.0, 1.2}, kBox), 0u);
}
