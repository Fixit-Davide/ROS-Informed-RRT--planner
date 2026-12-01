// The point-mass MPC alone: it tracks a reference, keeps its limits (speed, tilt, jerk,
// deviation from the reference) and solves in a few milliseconds.
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uav_controllers/point_mass_mpc.hpp"

using uav_controllers::integrate;
using uav_controllers::MpcBounds;
using uav_controllers::MpcParams;
using uav_controllers::PointMassMpc;
using uav_controllers::PointState;
using Eigen::Vector3d;

namespace
{

std::vector<PointState> holdAt(const Vector3d & p, int n)
{
  PointState s;
  s.p = p;
  return std::vector<PointState>(n, s);
}

// Applies the first jerk for dt and solves again, `ticks` times; returns the states flown.
std::vector<PointState> fly(
  PointMassMpc & mpc, PointState x, const std::vector<PointState> & ref, const MpcBounds & b,
  int ticks, double dt)
{
  std::vector<PointState> out;
  for (int i = 0; i < ticks; ++i) {
    Vector3d j;
    EXPECT_TRUE(mpc.solve(x, ref, b, j));
    EXPECT_LE(j.cwiseAbs().maxCoeff(), b.max_jerk + 1e-6);
    x = integrate(x, j, dt);
    out.push_back(x);
  }
  return out;
}

}  // namespace

TEST(PointMassMpc, IntegrateIsExactForAConstantJerk)
{
  PointState x;
  x.v = {1.0, 0.0, 0.0};
  x.a = {0.0, 2.0, 0.0};
  const Vector3d j(0.0, 0.0, 6.0);
  PointState n = x;
  for (int i = 0; i < 1000; ++i) {
    const double h = 1e-3;
    n.p += h * n.v + 0.5 * h * h * n.a + h * h * h / 6.0 * j;
    n.v += h * n.a + 0.5 * h * h * j;
    n.a += h * j;
  }
  const PointState e = integrate(x, j, 1.0);
  EXPECT_NEAR((e.p - Vector3d(1.0, 1.0, 1.0)).norm(), 0.0, 1e-12);
  EXPECT_NEAR((e.p - n.p).norm(), 0.0, 1e-9);
  EXPECT_NEAR((e.v - n.v).norm(), 0.0, 1e-9);
}

TEST(PointMassMpc, RejectsUnusableParameters)
{
  MpcParams p;
  p.horizon_steps = 1;
  EXPECT_THROW(PointMassMpc{p}, std::invalid_argument);
  p = MpcParams();
  p.max_deviation = 0.0;
  EXPECT_THROW(PointMassMpc{p}, std::invalid_argument);
}

TEST(PointMassMpc, ReachesAStepWithinTheSpeedAndTiltLimits)
{
  PointMassMpc mpc(MpcParams{});
  MpcBounds b;
  b.max_deviation = 100.0;  // the reference jumps: only the dynamic limits apply
  b.max_speed = 1.0;
  b.max_horizontal_accel = 1.5;
  const auto ref = holdAt({4.0, 3.0, 1.0}, mpc.params().horizon_steps);
  const auto flown = fly(mpc, PointState{}, ref, b, 200, 0.05);
  double vmax = 0.0, ahmax = 0.0, vzmax = 0.0;
  for (const auto & s : flown) {
    vmax = std::max(vmax, s.v.head<2>().norm());
    vzmax = std::max(vzmax, std::abs(s.v.z()));
    ahmax = std::max(ahmax, s.a.head<2>().norm());
  }
  // 16-sided speed polygon (2 %), 8-sided acceleration polygon (8 %).
  EXPECT_LE(vmax, 1.0 * 1.02 + 0.01);
  EXPECT_GT(vmax, 0.9);
  EXPECT_LE(vzmax, 1.0 + 0.01);
  EXPECT_LE(ahmax, 1.5 * 1.083 + 0.01);
  EXPECT_LT((flown.back().p - Vector3d(4.0, 3.0, 1.0)).norm(), 0.02);
  EXPECT_LT(flown.back().v.norm(), 0.02);
  EXPECT_LT(mpc.lastSolveSeconds(), 0.02);
}

TEST(PointMassMpc, StaysNearAReferenceThatTurnsASharpCorner)
{
  // A reference at 1 m/s along x that turns 90 deg onto y at (2, 0) without slowing: its
  // velocity changes direction at once, which no bounded jerk follows.
  PointMassMpc mpc(MpcParams{});
  const int n = mpc.params().horizon_steps;
  const double h = mpc.params().step;
  MpcBounds b;
  b.max_deviation = 0.3;
  auto refAt = [](double t) {
      PointState s;
      if (t < 2.0) {
        s.p = {t, 0.0, 2.0};
        s.v = {1.0, 0.0, 0.0};
      } else {
        s.p = {2.0, t - 2.0, 2.0};
        s.v = {0.0, 1.0, 0.0};
      }
      return s;
    };
  PointState x = refAt(0.0);
  const double dt = 0.05;
  double worst = 0.0, lateral = 0.0;
  for (int i = 0; i < 80; ++i) {
    const double t = i * dt;
    std::vector<PointState> ref;
    for (int k = 1; k <= n; ++k) {ref.push_back(refAt(t + k * h));}
    Vector3d j;
    ASSERT_TRUE(mpc.solve(x, ref, b, j));
    x = integrate(x, j, dt);
    worst = std::max(worst, (x.p - refAt(t + dt).p).norm());
    // Before the corner, the acceleration already points into the turn (+y).
    if (t + dt < 2.0) {lateral = std::max(lateral, x.a.y());}
  }
  EXPECT_LE(worst, 0.3 * 1.083 + 0.02);
  EXPECT_GT(lateral, 0.3);
  EXPECT_LT((x.p - refAt(80 * dt).p).norm(), 0.1);
}

TEST(PointMassMpc, SolvesInAFewMilliseconds)
{
  PointMassMpc mpc(MpcParams{});
  MpcBounds b;
  std::vector<PointState> ref;
  for (int k = 1; k <= mpc.params().horizon_steps; ++k) {
    PointState s;
    s.p = {1.5 * k * 0.1, 0.0, 2.0};
    s.v = {1.5, 0.0, 0.0};
    ref.push_back(s);
  }
  PointState x;
  x.p = {0.0, 0.0, 2.0};
  x.v = {1.5, 0.0, 0.0};
  double worst = 0.0, sum = 0.0;
  for (int i = 0; i < 50; ++i) {
    Vector3d j;
    ASSERT_TRUE(mpc.solve(x, ref, b, j));
    x = integrate(x, j, 0.05);
    for (auto & r : ref) {r.p.x() += 1.5 * 0.05;}
    if (i > 0) {worst = std::max(worst, mpc.lastSolveSeconds());}
    sum += mpc.lastSolveSeconds();
  }
  std::printf("mean solve: %.2f ms\n", sum / 50 * 1e3);
  std::printf("worst solve: %.2f ms\n", worst * 1e3);
  // About 0.6 ms on a desktop CPU; the control tick is 50 ms.
  EXPECT_LT(worst, 0.01);
}
