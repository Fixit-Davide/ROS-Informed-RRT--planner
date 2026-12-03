// The CBF safety filter: the velocity closest to the one asked for that keeps the vehicle's
// distance to each box from shrinking faster than alpha * distance.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_controller_server/safety_filter.hpp"

using uav_controller_server::BarrierBox;
using uav_controller_server::boxDistance;
using uav_controller_server::filterVelocity;
using uav_controller_server::SafetyFilterSettings;
using Eigen::Vector3d;

namespace
{

// mixed_field's ball (0.7 m) with the 0.1 m obstacle margin, grown by the x500's half box
// (0.45 x 0.45 x 0.3) and the 0.2 m filter margin.
BarrierBox ball(const Vector3d & at, const Vector3d & velocity)
{
  BarrierBox b;
  b.centre = at;
  b.half = Vector3d::Constant(0.35 + 0.1 + 0.2) + Vector3d(0.45, 0.45, 0.3);
  b.velocity = velocity;
  return b;
}

// Flies the filtered velocity (an ideal velocity tracker) for `time`, the boxes moving on.
double leastDistanceFlown(
  Vector3d p, const Vector3d & desired, std::vector<BarrierBox> boxes, double time,
  const SafetyFilterSettings & s)
{
  const double dt = 0.02;
  double least = 1e9;
  for (double t = 0.0; t < time; t += dt) {
    const auto r = filterVelocity(p, desired, boxes, s);
    p += r.velocity * dt;
    for (auto & b : boxes) {
      b.centre += b.velocity * dt;
      least = std::min(least, boxDistance(p, b.centre, b.half, nullptr));
    }
  }
  return least;
}

}  // namespace

TEST(SafetyFilter, BoxDistanceOutsideAndInside)
{
  const Vector3d c(0, 0, 0), h(1, 1, 1);
  Vector3d n;
  EXPECT_NEAR(boxDistance({3, 0, 0}, c, h, &n), 2.0, 1e-12);
  EXPECT_TRUE(n.isApprox(Vector3d(1, 0, 0)));
  EXPECT_NEAR(boxDistance({2, -2, 0}, c, h, &n), std::sqrt(2.0), 1e-12);
  EXPECT_TRUE(n.isApprox(Vector3d(1, -1, 0).normalized()));
  EXPECT_NEAR(boxDistance({0, 0, 0.8}, c, h, &n), -0.2, 1e-12);
  EXPECT_TRUE(n.isApprox(Vector3d(0, 0, 1)));
}

TEST(SafetyFilter, NothingNearbyLeavesTheVelocityAlone)
{
  const SafetyFilterSettings s;
  const Vector3d v(1.2, -0.3, 0.1);
  auto r = filterVelocity(Vector3d::Zero(), v, {}, s);
  EXPECT_FALSE(r.active);
  EXPECT_TRUE(r.velocity.isApprox(v));
  // Out of range, or close but going away from it.
  r = filterVelocity(Vector3d::Zero(), v, {ball({10, 0, 0}, {-1.5, 0, 0})}, s);
  EXPECT_EQ(r.constraints, 0);
  EXPECT_FALSE(r.active);
  r = filterVelocity(Vector3d::Zero(), v, {ball({-2.5, 0, 0}, {0, 0, 0})}, s);
  EXPECT_EQ(r.constraints, 1);
  EXPECT_FALSE(r.active);
}

TEST(SafetyFilter, FlyingAtAStillBoxSlowsDownBeforeIt)
{
  // At 1.5 m/s towards a box 3 m ahead: the approach speed is held to alpha * distance, so
  // the vehicle slows and stops short of it, without ever entering it.
  const SafetyFilterSettings s;
  const auto boxes = std::vector<BarrierBox>{ball({3.0, 0, 0}, Vector3d::Zero())};
  const auto r = filterVelocity(Vector3d::Zero(), {1.5, 0, 0}, boxes, s);
  // h = 3 - 1.1 = 1.9: up to 1.9 m/s towards it is allowed, 1.5 is.
  EXPECT_FALSE(r.active);
  const double least = leastDistanceFlown(Vector3d::Zero(), {1.5, 0, 0}, boxes, 10.0, s);
  EXPECT_GT(least, 0.0);
  EXPECT_LT(least, 0.05);  // and it does come close: it is only slowed, never stopped early
}

TEST(SafetyFilter, ABallComingAtTheVehicleMakesItBackAway)
{
  // Hovering, the ball coming at 1.5 m/s from 4 m: once h < 1.5 m the vehicle must back
  // away, and it never gets inside the ball's grown box.
  const SafetyFilterSettings s;
  const std::vector<BarrierBox> boxes{ball({4.0, 0, 0}, {-1.5, 0, 0})};
  const double least = leastDistanceFlown(Vector3d::Zero(), Vector3d::Zero(), boxes, 2.0, s);
  EXPECT_GT(least, 0.0);
  const auto r = filterVelocity({0, 0, 0}, Vector3d::Zero(), {ball({2.0, 0, 0}, {-1.5, 0, 0})}, s);
  EXPECT_TRUE(r.active);
  EXPECT_LT(r.velocity.x(), -0.5);
  EXPECT_NEAR(r.velocity.y(), 0.0, 1e-9);  // only along the line: min change
}

TEST(SafetyFilter, AWallBehindAndABallAheadIsReportedInfeasible)
{
  // The ball pushes back, the wall (still) right behind does not let it: the best compromise,
  // flagged.
  const SafetyFilterSettings s;
  BarrierBox wall;
  wall.centre = {-1.2, 0, 0};
  wall.half = {0.6, 3.0, 3.0};  // its face 0.0 m behind the vehicle's grown box
  const auto r = filterVelocity(
    Vector3d::Zero(), Vector3d::Zero(), {ball({1.6, 0, 0}, {-1.5, 0, 0}), wall}, s);
  EXPECT_TRUE(r.active);
  EXPECT_FALSE(r.feasible);
}

TEST(SafetyFilter, ACrossingBallIsLetThroughAhead)
{
  // The vehicle flies +x at 1.5 m/s, the ball crosses its way 3 m ahead along +y, from 3 m
  // to the side: the filter slows the vehicle so the ball passes first, never inside.
  const SafetyFilterSettings s;
  const std::vector<BarrierBox> boxes{ball({3.0, -3.0, 0}, {0, 1.5, 0})};
  const double least = leastDistanceFlown(Vector3d::Zero(), {1.5, 0, 0}, boxes, 5.0, s);
  EXPECT_GT(least, 0.0);
}
