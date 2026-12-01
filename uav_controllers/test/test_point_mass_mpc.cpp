// The point-mass MPC alone: it tracks a reference, keeps its limits (speed, tilt, thrust,
// jerk, deviation from the reference), models a lagging vehicle, and solves in a few
// milliseconds.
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

constexpr double kG = 9.81;

// Thrust per unit mass asked by state x (commanded acceleration, drag, gravity).
Vector3d thrust(const PointState & x, double drag)
{
  return x.c + drag * Vector3d(x.v.x(), x.v.y(), 0.0) + Vector3d(0.0, 0.0, kG);
}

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
    x = integrate(x, j, dt, mpc.params().accel_lag);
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
  x.c = x.a;
  const PointState e = integrate(x, j, 1.0);
  EXPECT_NEAR((e.p - Vector3d(1.0, 1.0, 1.0)).norm(), 0.0, 1e-12);
  EXPECT_NEAR((e.p - n.p).norm(), 0.0, 1e-9);
  EXPECT_NEAR((e.v - n.v).norm(), 0.0, 1e-9);
  EXPECT_NEAR((e.a - e.c).norm(), 0.0, 1e-12);
}

TEST(PointMassMpc, IntegrateWithALagIsExact)
{
  // a' = (c - a) / tau, c' = jerk, from a != c: against small Euler steps.
  const double tau = 0.15;
  PointState x;
  x.v = {1.0, 0.0, -0.5};
  x.a = {0.5, -1.0, 0.0};
  x.c = {0.0, 1.0, 2.0};
  const Vector3d j(3.0, -2.0, 1.0);
  PointState n = x;
  const double h = 1e-5;
  for (int i = 0; i < 70000; ++i) {
    n.p += h * n.v;
    n.v += h * n.a;
    n.a += h * (n.c - n.a) / tau;
    n.c += h * j;
  }
  const PointState e = integrate(x, j, 0.7, tau);
  EXPECT_NEAR((e.c - n.c).norm(), 0.0, 1e-6);
  EXPECT_NEAR((e.a - n.a).norm(), 0.0, 1e-4);
  EXPECT_NEAR((e.v - n.v).norm(), 0.0, 1e-4);
  EXPECT_NEAR((e.p - n.p).norm(), 0.0, 1e-4);
  // Two halves give the same as the whole.
  const PointState half = integrate(integrate(x, j, 0.35, tau), j, 0.35, tau);
  EXPECT_NEAR((half.p - e.p).norm(), 0.0, 1e-12);
  EXPECT_NEAR((half.a - e.a).norm(), 0.0, 1e-12);
}

TEST(PointMassMpc, RejectsUnusableParameters)
{
  MpcParams p;
  p.horizon_steps = 1;
  EXPECT_THROW(PointMassMpc{p}, std::invalid_argument);
  p = MpcParams();
  p.max_deviation = 0.0;
  EXPECT_THROW(PointMassMpc{p}, std::invalid_argument);
  p = MpcParams();
  p.accel_lag = -0.1;
  EXPECT_THROW(PointMassMpc{p}, std::invalid_argument);
}

TEST(PointMassMpc, ReachesAStepWithinTheSpeedAndTiltLimits)
{
  MpcParams p;
  p.max_tilt = std::atan(1.5 / kG);  // 1.5 m/s^2 horizontally at 1 g of thrust upward
  PointMassMpc mpc(p);
  MpcBounds b;
  b.max_deviation = 100.0;  // the reference jumps: only the dynamic limits apply
  b.max_speed = 1.0;
  const auto ref = holdAt({4.0, 3.0, 1.0}, mpc.params().horizon_steps);
  const auto flown = fly(mpc, PointState{}, ref, b, 200, 0.05);
  double vmax = 0.0, vzmax = 0.0, tilt = 0.0;
  for (const auto & s : flown) {
    vmax = std::max(vmax, s.v.head<2>().norm());
    vzmax = std::max(vzmax, std::abs(s.v.z()));
    const Vector3d f = thrust(s, 0.0);
    tilt = std::max(tilt, std::atan2(f.head<2>().norm(), f.z()));
  }
  // 16-sided speed polygon (2 %), 8-sided tilt cone (8 %).
  EXPECT_LE(vmax, 1.0 * 1.02 + 0.01);
  EXPECT_GT(vmax, 0.9);
  EXPECT_LE(vzmax, 1.0 + 0.01);
  EXPECT_LE(std::tan(tilt), std::tan(p.max_tilt) * 1.083 + 0.005);
  EXPECT_GT(std::tan(tilt), std::tan(p.max_tilt) * 0.9);  // it uses the tilt it has
  EXPECT_LT((flown.back().p - Vector3d(4.0, 3.0, 1.0)).norm(), 0.02);
  EXPECT_LT(flown.back().v.norm(), 0.02);
  EXPECT_LT(mpc.lastSolveSeconds(), 0.02);
}

TEST(PointMassMpc, KeepsTheThrustWithinTheMotorsRange)
{
  // Up 6 m and across 8 m as fast as it can: the climb takes thrust the tilt then lacks.
  MpcParams p;
  p.max_tilt = 0.6;
  p.drag = 0.12;
  p.max_jerk = 20.0;
  PointMassMpc mpc(p);
  MpcBounds b;
  b.max_deviation = 100.0;
  b.max_speed = 4.0;
  b.max_jerk = 20.0;
  b.max_thrust_accel = 12.5;
  b.min_thrust_accel = 6.3;
  auto check = [&](const std::vector<PointState> & flown, const Vector3d & goal) {
      double most = 0.0, least = 1e9, tilt = 0.0;
      for (const auto & s : flown) {
        const Vector3d f = thrust(s, p.drag);
        most = std::max(most, f.norm());
        least = std::min(least, f.z());
        tilt = std::max(tilt, std::atan2(f.head<2>().norm(), f.z()));
      }
      std::printf("thrust %.2f-%.2f m/s^2, tilt %.2f rad\n", least, most, tilt);
      EXPECT_LE(most, b.max_thrust_accel * 1.03);
      EXPECT_GT(most, b.max_thrust_accel * 0.95);  // it uses the thrust it has
      EXPECT_GE(least, b.min_thrust_accel - 0.02);
      EXPECT_LE(std::tan(tilt), std::tan(p.max_tilt) * 1.083 + 0.005);
      EXPECT_LT((flown.back().p - goal).norm(), 0.05);
    };
  check(fly(mpc, PointState{}, holdAt({8.0, 0.0, 6.0}, p.horizon_steps), b, 200, 0.05),
    {8.0, 0.0, 6.0});
  // Down: the thrust may not drop below the least.
  PointState top;
  top.p = {8.0, 0.0, 6.0};
  check(fly(mpc, top, holdAt({0.0, 0.0, 0.0}, p.horizon_steps), b, 200, 0.05), Vector3d::Zero());
}

TEST(PointMassMpc, ModellingTheLagTracksALaggingVehicleCloser)
{
  // The vehicle's acceleration follows the one commanded with tau = 0.15 s. An MPC that
  // knows it leads the command; one that does not falls behind in the corner.
  const double tau = 0.15, dt = 0.05;
  auto run = [&](double model_lag) {
      MpcParams p;
      p.accel_lag = model_lag;
      PointMassMpc mpc(p);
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
      double sum = 0.0;
      for (int i = 0; i < 100; ++i) {
        std::vector<PointState> ref;
        for (int k = 1; k <= p.horizon_steps; ++k) {ref.push_back(refAt(i * dt + k * p.step));}
        Vector3d j;
        EXPECT_TRUE(mpc.solve(x, ref, b, j));
        x = integrate(x, j, dt, tau);  // the vehicle
        sum += (x.p - refAt((i + 1) * dt).p).squaredNorm();
      }
      return std::sqrt(sum / 100);
    };
  const double with = run(tau), without = run(0.0);
  std::printf("rms tracking error: %.3f m with the lag modelled, %.3f m without\n", with, without);
  EXPECT_LT(with, 0.9 * without);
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
