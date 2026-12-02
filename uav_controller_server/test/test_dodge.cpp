// The dodge: out of a moving object's way by the move that stays clearest in time, aside, up
// or down, through free space; back only when that stays clear.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_controller_server/dodge.hpp"

using uav_controller_server::chooseDodge;
using uav_controller_server::DodgeObject;
using uav_controller_server::DodgeSettings;
using uav_controller_server::moveClearance;
using uav_controller_server::separation;
using Eigen::AlignedBox3d;
using Eigen::Vector3d;

namespace
{

const auto kFree = [](const Vector3d &) {return true;};

// mixed_field's flyer: a 0.7 m ball at 1.96 m (in the drone's frame), with the 0.1 m
// obstacle margin, coming at the drone at 1.5 m/s from `ahead` m.
DodgeObject ball(double ahead, double z = 1.96)
{
  DodgeObject o;
  o.centre = {0.0, ahead, z};
  o.half = Vector3d::Constant(0.35 + 0.1);
  o.velocity = {0.0, -1.5, 0.0};
  o.floating = true;
  return o;
}

// The x500 hovering under the ball's path, at 1.2 m.
const Vector3d kHover(0.0, 0.0, 1.2);

}  // namespace

TEST(Dodge, SeparationOfBoxes)
{
  const AlignedBox3d a(Vector3d(0, 0, 0), Vector3d(1, 1, 1));
  EXPECT_NEAR(separation(a, AlignedBox3d(Vector3d(2, 0, 0), Vector3d(3, 1, 1))), 1.0, 1e-12);
  EXPECT_NEAR(separation(a, AlignedBox3d(Vector3d(2, 2, 0), Vector3d(3, 3, 1))), std::sqrt(2.0), 1e-12);
  EXPECT_NEAR(separation(a, AlignedBox3d(Vector3d(0.8, 0, 0), Vector3d(3, 1, 1))), -0.2, 1e-12);
}

TEST(Dodge, ABallComingUnderItsPathIsNotClimbedPast)
{
  // The old dodge climbed over the ball's swept box: 2 m up at 1 m/s, through the ball's
  // height as it arrived. In time, that move hits it.
  const DodgeSettings s;
  const std::vector<DodgeObject> objects{ball(3.0)};
  EXPECT_LT(
    moveClearance(kHover, Vector3d::Zero(), Vector3d(0, 0, 2.0), s.speed, s.horizon, objects, s),
    0.0);
  // Backing away along its path only puts the meeting off.
  EXPECT_LT(
    moveClearance(kHover, Vector3d::Zero(), Vector3d(0, -1.6, 0), s.speed, s.horizon + s.after,
    objects, s), 0.0);
  const auto c = chooseDodge(kHover, Vector3d::Zero(), Vector3d::Zero(), objects, s, kFree);
  ASSERT_TRUE(c.threat);
  EXPECT_GE(c.clearance, 0.0);
  EXPECT_LE(c.target.z(), 0.0);  // aside or down, never up past it
  EXPECT_GT(std::abs(c.target.x()) + std::abs(c.target.z()), 0.4);  // out of its path
  std::printf("dodge (%.2f, %.2f, %.2f) m, clearance %.2f m\n", c.target.x(), c.target.y(),
    c.target.z(), c.clearance);
}

TEST(Dodge, APersonWalkingAtTheVehicleIsAvoidedAside)
{
  // A person (from the ground up to 1.8 m) walking at the hovering drone at 1 m/s.
  DodgeObject person;
  person.centre = {0.0, 3.0, 0.9};
  person.half = {0.35, 0.35, 1.0};
  person.velocity = {0.0, -1.0, 0.0};
  person.floating = false;
  const DodgeSettings s;
  const auto c = chooseDodge(kHover, Vector3d::Zero(), Vector3d::Zero(), {person}, s, kFree);
  ASSERT_TRUE(c.threat);
  EXPECT_GE(c.clearance, 0.0);
  EXPECT_GT(c.target.head<2>().norm(), 0.5);
}

TEST(Dodge, OnlyThroughFreeSpace)
{
  // In a 1 m wide corridor along y (walls at |x| > 0.5 for the vehicle's centre) with the
  // ball coming down it: not aside; down (under it) is clear.
  const auto corridor = [](const Vector3d & p) {return std::abs(p.x()) < 0.5;};
  const DodgeSettings s;
  const auto c = chooseDodge(kHover, Vector3d::Zero(), Vector3d::Zero(), {ball(3.0)}, s, corridor);
  ASSERT_TRUE(c.threat);
  EXPECT_LT(std::abs(c.target.x()), 0.5);
  EXPECT_LT(c.target.z(), 0.0);
  EXPECT_GE(kHover.z() + c.target.z(), s.floor - 1e-9);
}

TEST(Dodge, NotUnderTheFloorNorOverTheCeiling)
{
  DodgeSettings s;
  s.floor = 1.0;
  s.ceiling = 1.5;
  // 4 m away: time to move 1.2 m aside (from 3 m it would reach the vehicle first).
  const auto c = chooseDodge(kHover, Vector3d::Zero(), Vector3d::Zero(), {ball(4.0)}, s, kFree);
  ASSERT_TRUE(c.threat);
  EXPECT_GE(kHover.z() + c.target.z(), s.floor - 1e-9);
  EXPECT_LE(kHover.z() + c.target.z(), s.ceiling + 1e-9);
  EXPECT_GE(c.clearance, 0.0);  // aside, then
}

TEST(Dodge, BackOnlyWhenThatStaysClear)
{
  const DodgeSettings s;
  // Dodged 2 m up; the ball, out of view, published from where it was last seen to where it
  // should be: still under the vehicle. Staying is clear, going back down is not.
  DodgeObject hidden = ball(0.0);
  hidden.velocity.setZero();
  hidden.half = {1.0, 1.5, 0.45};
  auto c = chooseDodge(kHover, Vector3d(0, 0, 2.0), Vector3d(0, 0, 2.0), {hidden}, s, kFree);
  EXPECT_FALSE(c.threat);
  EXPECT_FALSE(c.back_ok);
  // Gone: back.
  c = chooseDodge(kHover, Vector3d(0, 0, 2.0), Vector3d(0, 0, 2.0), {}, s, kFree);
  EXPECT_FALSE(c.threat);
  EXPECT_TRUE(c.back_ok);
  // Flying away: no threat, back.
  DodgeObject away = ball(2.0);
  away.velocity = -away.velocity;
  c = chooseDodge(kHover, Vector3d::Zero(), Vector3d::Zero(), {away}, s, kFree);
  EXPECT_FALSE(c.threat);
  EXPECT_TRUE(c.back_ok);
}

TEST(Dodge, ADodgeAsideIsLeftWhenThePathMovesIntoAWall)
{
  // Kept 1.6 m aside while the path moved on next to a wall: that point is not free.
  const auto wall = [](const Vector3d & p) {return p.x() < 1.0;};
  const DodgeSettings s;
  const auto c = chooseDodge(kHover, Vector3d(1.6, 0, 0), Vector3d(1.6, 0, 0), {}, s, wall);
  EXPECT_FALSE(c.here_free);
}

TEST(Dodge, ADodgeUnderwayKeepsItsTarget)
{
  // Half way to a target aside, with the ball still coming: the same target, not a new one
  // of about the same clearance.
  const DodgeSettings s;
  const Vector3d target(1.6, 0.0, 0.0);
  const auto c = chooseDodge(kHover, Vector3d(0.8, 0, 0), target, {ball(3.0)}, s, kFree);
  ASSERT_TRUE(c.threat);
  EXPECT_LT((c.target - target).norm(), 1e-9);
}
