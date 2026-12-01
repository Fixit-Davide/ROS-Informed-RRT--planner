// The MPC follower loaded through pluginlib and configured on a lifecycle node, as the
// controller server does, then driven tick by tick against a vehicle that tracks the
// setpoint exactly; compared with the jerk-limited follower on the same paths.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "uav_controllers/mpc_follower.hpp"
#include "uav_nav_core/path_follower.hpp"

using uav_nav_core::ArcLengthPath;
using uav_nav_core::PathFollower;
using uav_nav_core::Reference;
using uav_nav_core::Setpoint;
using Eigen::Vector3d;

namespace
{

constexpr double kDt = 0.05;

std::shared_ptr<const ArcLengthPath> polyline(const std::vector<Vector3d> & pts)
{
  return std::make_shared<const ArcLengthPath>(pts);
}

// 6 m east, then 6 m north: a sharp 90 deg corner.
std::shared_ptr<const ArcLengthPath> corner()
{
  return polyline({{0.0, 0.0, 2.0}, {6.0, 0.0, 2.0}, {6.0, 6.0, 2.0}});
}

struct Flight
{
  std::vector<Setpoint> sp;
  int ticks{0};
  double max_speed{0.0};
  double max_dv{0.0};      // largest change of the velocity sent between ticks [m/s]
  double max_offset{0.0};  // largest distance of the position sent from the path [m]
  double max_lateral{0.0};  // largest acceleration sent across the path's direction
};

// Ticks until the reference rests at s_stop and the setpoint has settled, at most `limit`.
Flight fly(
  PathFollower & f, const ArcLengthPath & path, Reference & ref, double s_stop, int limit = 2000)
{
  Flight r;
  Vector3d vehicle = path.position(ref.s);
  Vector3d prev_v = Vector3d::Zero();
  while (r.ticks < limit) {
    const auto sp = f.update(ref, s_stop, vehicle, kDt);
    vehicle = sp.position;
    r.sp.push_back(sp);
    r.max_speed = std::max(r.max_speed, sp.velocity.norm());
    r.max_dv = std::max(r.max_dv, (sp.velocity - prev_v).norm());
    prev_v = sp.velocity;
    const double s = path.project(sp.position);
    r.max_offset = std::max(r.max_offset, (path.position(s) - sp.position).norm());
    const Vector3d t = path.tangent(s);
    r.max_lateral = std::max(r.max_lateral, (sp.acceleration - sp.acceleration.dot(t) * t).norm());
    ++r.ticks;
    if (ref.s >= s_stop - 1e-9 && ref.v == 0.0 && sp.velocity.norm() < 0.01 &&
      (sp.position - path.position(s_stop)).norm() < 0.01)
    {
      break;
    }
  }
  return r;
}

}  // namespace

class MpcFollowerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("mpc_follower_test");
    mpc_ = loader_.createSharedInstance("uav_controllers::MpcFollower");
    mpc_->configure(node_, "path_follower");
    jerk_ = loader_.createSharedInstance("uav_controllers::JerkLimitedFollower");
    jerk_->configure(node_, "path_follower");
  }

  const uav_controllers::MpcFollower & mpc() const
  {
    return dynamic_cast<const uav_controllers::MpcFollower &>(*mpc_);
  }

  pluginlib::ClassLoader<PathFollower> loader_{"uav_nav_core", "uav_nav_core::PathFollower"};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  PathFollower::Ptr mpc_, jerk_;
};

TEST_F(MpcFollowerTest, DeclaresItsParameters)
{
  EXPECT_EQ(node_->get_parameter("path_follower.mpc.horizon_steps").as_int(), 20);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.mpc.max_deviation").as_double(), 0.15);
  // The jerk-limited follower's own limits are shared.
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.max_speed").as_double(), 1.5);
}

TEST_F(MpcFollowerTest, StraightPathReachesTheEndAtRestWithinTheLimits)
{
  const auto path = polyline({{0.0, 0.0, 2.0}, {12.0, 0.0, 2.0}});
  mpc_->setPath(path);
  Reference ref;
  const Flight f = fly(*mpc_, *path, ref, path->length());
  EXPECT_LT(f.ticks, 2000);
  EXPECT_DOUBLE_EQ(ref.s, 12.0);
  EXPECT_LE(f.max_speed, 1.5 * 1.02 + 0.01);
  EXPECT_GT(f.max_speed, 1.4);
  EXPECT_LT(f.max_offset, 0.005);  // the QP's tolerance
  EXPECT_EQ(mpc().fallbacks(), 0u);
  EXPECT_LT(mpc().maxSolveSeconds(), 0.02);
}

TEST_F(MpcFollowerTest, TurnsACornerSmoothlyWithinTheDeviation)
{
  const auto path = corner();
  Reference r1, r2;
  mpc_->setPath(path);
  const Flight m = fly(*mpc_, *path, r1, path->length());
  jerk_->setPath(path);
  const Flight j = fly(*jerk_, *path, r2, path->length());
  std::printf(
    "corner: dv %.3f (jerk-limited %.3f) m/s per tick, lateral %.2f m/s^2, offset %.3f m, "
    "%d ticks (%d), worst solve %.2f ms\n", m.max_dv, j.max_dv, m.max_lateral, m.max_offset,
    m.ticks, j.ticks, mpc().maxSolveSeconds() * 1e3);

  // The jerk-limited velocity swings onto the new direction from one tick to the next; the
  // MPC's turns at bounded jerk, with the acceleration across the path as feed-forward.
  EXPECT_LT(m.max_dv, 0.5 * j.max_dv);
  EXPECT_LT(m.max_dv, 4.0 * 1.732 * kDt * kDt + 3.57 * kDt * 1.1);
  EXPECT_GT(m.max_lateral, 0.2);
  EXPECT_LT(j.max_lateral, 1e-9);
  // It cuts the corner, by at most max_deviation (8-sided polygon).
  EXPECT_GT(m.max_offset, 0.02);
  EXPECT_LE(m.max_offset, 0.15 * 1.083 + 0.01);
  EXPECT_EQ(mpc().fallbacks(), 0u);
  // Same pace: it follows the jerk-limited reference.
  EXPECT_NEAR(m.ticks, j.ticks, 20);
}

TEST(MpcFollowerSolver, KeepsSolvingAfterTheSolverFails)
{
  // 60 random paths spliced one after the other (climbs, stops short, uneven ticks): the
  // QP solver fails now and then (qpOASES, a degenerate active set). It used to refuse every
  // problem after its first failure; it is now restarted, and at most a few ticks fall back.
  uav_controllers::MpcFollower f(uav_controllers::FollowerParams{}, uav_controllers::MpcParams{});
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Vector3d vehicle(0.0, 0.0, 2.0);
  Reference ref;
  for (int seg = 0; seg < 60; ++seg) {
    std::vector<Vector3d> pts{vehicle};
    Vector3d p = vehicle;
    for (int i = 0; i < 9; ++i) {
      p += Vector3d(1.5 * u(rng), 1.5 * u(rng), 0.6 * u(rng));
      pts.push_back(p);
    }
    const auto path = polyline(pts);
    f.setPath(path);
    ref.s = 0.0;
    const double stop = u(rng) > 0.0 ? path->length() : (0.5 + 0.5 * u(rng)) * 3.0;
    const int ticks = 20 + static_cast<int>(40 * (1.0 + u(rng)));
    for (int t = 0; t < ticks; ++t) {
      double dt = 0.05 + 0.02 * u(rng);
      if (u(rng) > 0.97) {dt = 0.15;}
      vehicle = f.update(ref, std::min(stop, path->length()), vehicle, dt).position;
    }
  }
  std::printf("%zu solves, %zu solver restarts, %zu fallbacks, worst %.1f ms\n", f.solves(),
    f.restarts(), f.fallbacks(), f.maxSolveSeconds() * 1e3);
  EXPECT_GT(f.solves(), 3000u);
  EXPECT_LE(f.fallbacks(), 5u);
  EXPECT_LT(f.maxSolveSeconds(), 0.05);  // within a 20 Hz tick, restarts included
}

TEST_F(MpcFollowerTest, StopsAtTheStopPoint)
{
  const auto path = polyline({{0.0, 0.0, 2.0}, {20.0, 0.0, 2.0}});
  mpc_->setPath(path);
  Reference ref;
  const Flight f = fly(*mpc_, *path, ref, 8.0);
  EXPECT_DOUBLE_EQ(ref.s, 8.0);
  for (const auto & sp : f.sp) {EXPECT_LE(sp.position.x(), 8.0 + 0.01);}
  EXPECT_NEAR(f.sp.back().position.x(), 8.0, 0.01);
}

TEST_F(MpcFollowerTest, ASplicedPathContinuesWithoutAJump)
{
  const auto path = polyline({{0.0, 0.0, 2.0}, {6.0, 0.0, 2.0}, {6.0, 6.0, 2.0}});
  mpc_->setPath(path);
  Reference ref;
  Vector3d vehicle = path->position(0.0);
  Setpoint last;
  for (int i = 0; i < 70; ++i) {  // 3.5 s: cruising, before the corner
    last = mpc_->update(ref, path->length(), vehicle, kDt);
    vehicle = last.position;
  }
  ASSERT_GT(ref.v, 1.0);
  // The server splices: the old path from the reference on, then a new route.
  auto pts = path->slice(ref.s, 6.0);
  pts.push_back({6.0, -6.0, 2.0});
  const auto next = polyline(pts);
  mpc_->setPath(next);
  ref.s = 0.0;
  const auto sp = mpc_->update(ref, next->length(), vehicle, kDt);
  EXPECT_LT((sp.position - last.position).norm(), last.velocity.norm() * kDt + 0.01);
  EXPECT_LT((sp.velocity - last.velocity).norm(), 0.1);
}

TEST_F(MpcFollowerTest, ANewPathFarAwayStartsFromItsReference)
{
  const auto path = polyline({{0.0, 0.0, 2.0}, {6.0, 0.0, 2.0}});
  mpc_->setPath(path);
  Reference ref;
  fly(*mpc_, *path, ref, path->length());
  // Later, from hover somewhere else.
  const auto other = polyline({{20.0, 20.0, 3.0}, {25.0, 20.0, 3.0}});
  mpc_->setPath(other);
  Reference r2;
  const auto sp = mpc_->update(r2, other->length(), other->position(0.0), kDt);
  EXPECT_LT((sp.position - other->position(0.0)).norm(), 0.01);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
