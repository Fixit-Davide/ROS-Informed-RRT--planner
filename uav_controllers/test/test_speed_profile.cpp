#include <cmath>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "uav_controllers/speed_profile.hpp"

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
  const SpeedProfile p(std::make_shared<const ArcLengthPath>(pts), limits());
  const double v_corner = std::sqrt(1.0 / (M_PI_2 / 1.0));
  EXPECT_NEAR(p.speedLimit(5.0 - 1e-9), v_corner, 1e-6);
  EXPECT_GT(p.speedLimit(2.0), v_corner);
}

TEST(SpeedProfile, RejectsNonPositiveLimitsAndHandlesEmptyPaths)
{
  Limits bad = limits();
  bad.max_accel = 0.0;
  EXPECT_THROW(SpeedProfile(straight(5.0, 1.0), bad), std::invalid_argument);
  const SpeedProfile empty(std::make_shared<const ArcLengthPath>(), limits());
  EXPECT_TRUE(empty.empty());
  EXPECT_DOUBLE_EQ(empty.speedLimit(1.0), 0.0);
}
