#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "uav_controllers/speed_profile.hpp"
#include "uav_nav_core/collision_world.hpp"
#include "uav_nav_core/polyline.hpp"

using uav_controllers::Limits;
using uav_controllers::SpeedProfile;
using uav_nav_core::ArcLengthPath;
using Eigen::Vector3d;

namespace
{

Limits limits()
{
  Limits l;
  l.max_speed = 2.0;
  l.max_accel = 1.0;
  l.max_lateral_accel = 1.0;
  return l;
}

std::shared_ptr<const ArcLengthPath> straight(double length, double spacing)
{
  std::vector<Vector3d> pts;
  for (double x = 0.0; x <= length + 1e-9; x += spacing) {pts.emplace_back(x, 0.0, 2.0);}
  return std::make_shared<const ArcLengthPath>(pts);
}

}  // namespace

TEST(SpeedProfile, BrakesToRestAtTheEnd)
{
  const SpeedProfile p(straight(10.0, 1.0), limits());
  EXPECT_DOUBLE_EQ(p.speedLimit(0.0), 2.0);
  EXPECT_DOUBLE_EQ(p.speedLimit(10.0), 0.0);
  // v = sqrt(2 a d) within braking distance of the end (a = 1, d = 1 m).
  EXPECT_NEAR(p.speedLimit(9.0), std::sqrt(2.0), 1e-9);
  // Monotonically non-increasing on a straight path.
  for (double s = 0.0; s < 10.0; s += 0.1) {
    EXPECT_GE(p.speedLimit(s) + 1e-12, p.speedLimit(s + 0.1));
  }
}

TEST(SpeedProfile, CornersAreSlowerThanStraights)
{
  // 90 deg corner with 1 m segments: kappa = (pi / 2) / 1 m, v = sqrt(a_lat / kappa).
  std::vector<Vector3d> pts;
  for (int i = 0; i <= 5; ++i) {pts.emplace_back(i, 0.0, 2.0);}
  for (int i = 1; i <= 5; ++i) {pts.emplace_back(5.0, i, 2.0);}
  Limits l = limits();
  l.corner_deviation = 0.0;  // the curvature limit alone
  const SpeedProfile p(std::make_shared<const ArcLengthPath>(pts), l);
  const double v_corner = std::sqrt(1.0 / (M_PI_2 / 1.0));
  EXPECT_NEAR(p.speedLimit(5.0 - 1e-9), v_corner, 1e-6);
  EXPECT_GT(p.speedLimit(2.0), v_corner);
}

// An L of two 5 m legs turning by `deg`.
std::shared_ptr<const ArcLengthPath> corner(double deg)
{
  const double t = deg * M_PI / 180.0;
  return std::make_shared<const ArcLengthPath>(std::vector<Vector3d>{
    {0.0, 0.0, 2.0}, {5.0, 0.0, 2.0}, {5.0 + 5.0 * std::cos(t), 5.0 * std::sin(t), 2.0}});
}

TEST(SpeedProfile, SharpCornersBetweenLongLegsAreSlowEnoughToStayClose)
{
  // 5 m legs: the curvature limit alone allows 1.78 m/s at 90 deg (capped at 2).
  Limits l = limits();
  l.corner_deviation = 0.0;
  EXPECT_NEAR(SpeedProfile(corner(90.0), l).speedLimit(5.0 - 1e-9), std::sqrt(5.0 / M_PI_2), 1e-6);
  // Within 0.15 m: r = 0.15 / (1 / cos(45 deg) - 1) = 0.362 m, v = sqrt(1 * r) = 0.60 m/s.
  l.corner_deviation = 0.15;
  const double r90 = 0.15 / (1.0 / std::cos(M_PI_4) - 1.0);
  EXPECT_NEAR(SpeedProfile(corner(90.0), l).speedLimit(5.0 - 1e-9), std::sqrt(r90), 1e-6);
  // 45 deg: r = 1.82 m, v = 1.35 m/s; 20 deg: r = 9.8 m, not limited (2 m/s).
  const double r45 = 0.15 / (1.0 / std::cos(M_PI / 8.0) - 1.0);
  EXPECT_NEAR(SpeedProfile(corner(45.0), l).speedLimit(5.0 - 1e-9), std::sqrt(r45), 1e-6);
  EXPECT_NEAR(SpeedProfile(corner(20.0), l).speedLimit(5.0 - 1e-9), 2.0, 1e-6);
  // Sharper is slower, and a U-turn stops.
  EXPECT_LT(
    SpeedProfile(corner(120.0), l).speedLimit(5.0 - 1e-9),
    SpeedProfile(corner(90.0), l).speedLimit(5.0 - 1e-9));
  EXPECT_NEAR(SpeedProfile(corner(180.0), l).speedLimit(5.0 - 1e-9), 0.0, 1e-3);
  // It brakes before the corner at max_accel: 1 m before, sqrt(v^2 + 2 a d).
  EXPECT_NEAR(SpeedProfile(corner(90.0), l).speedLimit(4.0), std::sqrt(r90 + 2.0), 1e-6);
}

TEST(SpeedProfile, ACornerCutIntoSmallBendsIsOneCorner)
{
  // 90 deg turned in three 30 deg bends 0.3 m apart, between 5 m legs: each bend alone
  // (30 deg: r = 4.3 m, 2.07 m/s) would not slow down, the window sees about 90 deg.
  std::vector<Vector3d> pts{{0.0, 0.0, 2.0}};
  Vector3d p(5.0, 0.0, 2.0), dir(1.0, 0.0, 0.0);
  pts.push_back(p);
  for (int k = 1; k <= 3; ++k) {
    const double a = k * M_PI / 6.0;
    dir = Vector3d(std::cos(a), std::sin(a), 0.0);
    p += 0.3 * dir;
    pts.push_back(p);
  }
  pts.push_back(p + 5.0 * dir);
  Limits l = limits();
  l.corner_deviation = 0.15;
  const SpeedProfile prof(std::make_shared<const ArcLengthPath>(pts), l);
  double v_min = 10.0;
  for (double s = 4.0; s < 7.0; s += 0.01) {v_min = std::min(v_min, prof.speedLimit(s));}
  EXPECT_LT(v_min, 0.75);  // ~0.6 m/s for a 90 deg corner within 0.15 m
}

TEST(SpeedProfile, ARoundedCornerIsTakenFaster)
{
  // 10 m legs, 90 deg, the follower's defaults (1.5 m/s, 1 m/s^2 lateral, 0.15 m deviation).
  Limits l;
  const std::vector<Vector3d> sharp{{-10, 0, 2}, {0, 0, 2}, {0, 10, 2}};
  uav_nav_core::CornerRounding o;
  o.max_radius = 1.5;
  const uav_nav_core::CollisionWorld open(nullptr, {1.2, 1.2, 0.9});
  const auto rounded = uav_nav_core::roundCorners(open, sharp, o);
  const auto minSpeed = [&](const std::vector<Vector3d> & pts) {
      auto path = std::make_shared<const ArcLengthPath>(uav_nav_core::densify(pts, 1.0));
      const SpeedProfile p(path, l);
      double v = 1e9;
      for (double s = 3.0; s < path->length() - 3.0; s += 0.05) {v = std::min(v, p.speedLimit(s));}
      return v;
    };
  const double v_sharp = minSpeed(sharp), v_round = minSpeed(rounded);
  EXPECT_LT(v_sharp, 0.75);                          // the corner_deviation limit (~0.6-0.7)
  EXPECT_NEAR(v_round, std::sqrt(1.0 * 1.5), 0.06);  // sqrt(a_lat r) = 1.22 m/s
}

TEST(SpeedProfile, RejectsNonPositiveLimitsAndHandlesEmptyPaths)
{
  Limits bad = limits();
  bad.max_accel = 0.0;
  EXPECT_THROW(SpeedProfile(straight(5.0, 1.0), bad), std::invalid_argument);
  bad = limits();
  bad.corner_deviation = -0.1;
  EXPECT_THROW(SpeedProfile(straight(5.0, 1.0), bad), std::invalid_argument);
  const SpeedProfile empty(std::make_shared<const ArcLengthPath>(), limits());
  EXPECT_TRUE(empty.empty());
  EXPECT_DOUBLE_EQ(empty.speedLimit(1.0), 0.0);
}

TEST(SpeedProfile, VertexCapsSlowItDownWhereTheyAreAndBrakeAheadOfThem)
{
  // 20 m straight at 1 m spacing, capped to 0.8 m/s at vertices 10 to 12 (a wall alongside).
  const auto path = straight(20.0, 1.0);
  std::vector<double> caps(path->points().size(), -1.0);
  for (int i = 10; i <= 12; ++i) {caps[i] = 0.8;}
  const SpeedProfile p(path, limits(), caps);
  EXPECT_NEAR(p.speedLimit(10.0), 0.8, 1e-9);
  EXPECT_NEAR(p.speedLimit(11.5), 0.8, 1e-9);
  // The segment into a capped vertex holds its cap; before it, braking at max_accel to reach
  // that at vertex 9: sqrt(0.8^2 + 2 * 1 * 1.5) half a metre before it.
  EXPECT_NEAR(p.speedLimit(9.0), 0.8, 1e-9);
  EXPECT_NEAR(p.speedLimit(8.5), std::sqrt(0.64 + 3.0), 1e-9);
  EXPECT_DOUBLE_EQ(p.speedLimit(3.0), 2.0);
  EXPECT_DOUBLE_EQ(p.speedLimit(15.0), 2.0);
  // The wrong number of caps is ignored.
  const SpeedProfile q(path, limits(), {0.1, 0.1});
  EXPECT_DOUBLE_EQ(q.speedLimit(10.0), 2.0);
}
