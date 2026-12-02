// The MPC follower loaded through pluginlib and configured on a lifecycle node, as the
// controller server does, then driven tick by tick against a vehicle that tracks the
// setpoint exactly; compared with the jerk-limited follower on the same paths.
#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <utility>
#include <memory>
#include <random>
#include <thread>
#include <chrono>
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

TEST(VehicleParams, X500NumbersFromItsGazeboModel)
{
  const uav_controllers::VehicleParams v;
  EXPECT_NEAR(v.maxThrust(), 34.19, 0.01);       // 4 x 8.54858e-6 x 1000^2 N
  EXPECT_NEAR(v.hoverRotorSpeed(), 791.6, 0.5);  // sqrt(m g / (4 k))
  EXPECT_NEAR(v.drag(), 0.117, 0.001);           // 4 x 8.06428e-5 x 791.6 / m
  EXPECT_NEAR(v.mass * 9.81 / v.maxThrust(), 0.627, 0.001);
}

TEST(VehicleParams, AThrustRangeWithoutHoverIsRejected)
{
  uav_controllers::FollowerParams f;
  uav_controllers::MpcParams m;
  uav_controllers::VehicleParams v;
  EXPECT_NO_THROW(uav_controllers::MpcFollower(f, m, v, 0.8, 0.4));
  EXPECT_THROW(uav_controllers::MpcFollower(f, m, v, 0.6, 0.4), std::invalid_argument);
  v.mass = 4.0;  // more than the rotors lift
  EXPECT_THROW(uav_controllers::MpcFollower(f, m, v, 0.8, 0.4), std::invalid_argument);
}

TEST(MpcFollowerDeadTime, AnUnusableDeadTimeIsRejected)
{
  uav_controllers::FollowerParams f;
  uav_controllers::MpcParams m;
  EXPECT_NO_THROW(uav_controllers::MpcFollower(f, m, {}, 0.8, 0.4, 0.2));
  EXPECT_THROW(uav_controllers::MpcFollower(f, m, {}, 0.8, 0.4, -0.1), std::invalid_argument);
  EXPECT_THROW(uav_controllers::MpcFollower(f, m, {}, 0.8, 0.4, 1.5), std::invalid_argument);
}

TEST_F(MpcFollowerTest, DeclaresItsParameters)
{
  EXPECT_EQ(node_->get_parameter("path_follower.mpc.horizon_steps").as_int(), 20);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.mpc.max_deviation").as_double(), 0.15);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.mpc.accel_lag").as_double(), 0.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.mpc.dead_time").as_double(), 0.0);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.mpc.max_thrust_ratio").as_double(), 0.8);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.vehicle.mass").as_double(), 2.1843);
  EXPECT_EQ(node_->get_parameter("path_follower.vehicle.rotors").as_int(), 4);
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

TEST_F(MpcFollowerTest, SendsTheRotorDragAsFeedForward)
{
  const auto path = polyline({{0.0, 0.0, 2.0}, {20.0, 0.0, 2.0}});
  mpc_->setPath(path);
  Reference ref;
  Vector3d vehicle = path->position(0.0);
  Setpoint sp;
  for (int i = 0; i < 160; ++i) {  // 8 s: cruising at 1.5 m/s
    sp = mpc_->update(ref, path->length(), vehicle, kDt);
    vehicle = sp.position;
  }
  ASSERT_NEAR(sp.velocity.x(), 1.5, 0.01);
  const double drag = uav_controllers::VehicleParams{}.drag();
  EXPECT_NEAR(sp.acceleration.x(), drag * 1.5, 0.01);
  EXPECT_NEAR(sp.acceleration.y(), 0.0, 1e-6);
  EXPECT_NEAR(sp.acceleration.z(), 0.0, 1e-6);  // no drag on the vertical
}

TEST(MpcFollowerLag, WithALagTheAccelerationSentLeadsTheMotion)
{
  // accel_lag set: the acceleration sent leads the vehicle's (the derivative of the velocity
  // sent) while it changes, and both agree once it settles.
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "mpc_follower_lag_test", rclcpp::NodeOptions().parameter_overrides(
      {{"path_follower.mpc.accel_lag", 0.15},
        {"path_follower.vehicle.rotor_drag_coefficient", 0.0}}));
  pluginlib::ClassLoader<PathFollower> loader{"uav_nav_core", "uav_nav_core::PathFollower"};
  auto f = loader.createSharedInstance("uav_controllers::MpcFollower");
  f->configure(node, "path_follower");
  const auto path = corner();
  f->setPath(path);
  Reference ref;
  const Flight m = fly(*f, *path, ref, path->length());
  double lead = 0.0;
  for (size_t i = 1; i + 1 < m.sp.size(); ++i) {
    const Vector3d a_motion = (m.sp[i + 1].velocity - m.sp[i - 1].velocity) / (2.0 * kDt);
    lead = std::max(lead, (m.sp[i].acceleration - a_motion).norm());
  }
  std::printf("lag 0.15 s: largest gap between the acceleration sent and the motion's %.2f "
    "m/s^2, offset %.3f m\n", lead, m.max_offset);
  EXPECT_GT(lead, 0.1);
  EXPECT_LT((m.sp.back().acceleration).norm(), 0.01);
  EXPECT_LE(m.max_offset, 0.15 * 1.083 + 0.01);
  EXPECT_EQ(dynamic_cast<const uav_controllers::MpcFollower &>(*f).fallbacks(), 0u);
}

namespace
{

uav_controllers::VehicleParams noDrag()
{
  uav_controllers::VehicleParams v;
  v.rotor_drag_coefficient = 0.0;
  return v;
}

// The vehicle in closed loop with a PX4-like position controller: the acceleration it asks
// for is the one sent plus position and velocity feedback (PX4's SITL gains); the vehicle
// reaches it after a dead time of 0.2 s, then with a lag of 0.05 s (as fitted on SITL).
// Returns the rms distance between the vehicle and the position sent, and its top speed.
std::pair<double, double> flyDelayedVehicle(uav_controllers::MpcFollower & f)
{
  constexpr double kDead = 0.2, kLag = 0.05, kSub = 0.005;
  constexpr double kPosP = 0.95, kVelP = 1.8;
  const auto path = corner();
  f.setPath(path);
  Reference ref;
  Vector3d p = path->position(0.0), v = Vector3d::Zero(), a = Vector3d::Zero();
  std::deque<Vector3d> pipe(static_cast<size_t>(std::lround(kDead / kSub)), Vector3d::Zero());
  double sum = 0.0, top = 0.0;
  int n = 0;
  for (int tick = 0; tick < 400; ++tick) {
    const Setpoint sp = f.update(ref, path->length(), p, kDt);
    for (int k = 0; k < static_cast<int>(std::lround(kDt / kSub)); ++k) {
      pipe.push_back(sp.acceleration + kVelP * (sp.velocity + kPosP * (sp.position - p) - v));
      const Vector3d asked = pipe.front();
      pipe.pop_front();
      a += (asked - a) * (1.0 - std::exp(-kSub / kLag));
      p += v * kSub + 0.5 * a * kSub * kSub;
      v += a * kSub;
    }
    sum += (p - sp.position).squaredNorm();
    top = std::max(top, v.norm());
    ++n;
  }
  return {std::sqrt(sum / n), top};
}

}  // namespace

TEST(MpcFollowerDeadTime, TheAccelerationSentLeadsTheMotionByTheDeadTime)
{
  // No lag: the acceleration sent now is the one the setpoints have dead_time later.
  constexpr double kDead = 0.2;
  constexpr int kLead = 4;  // ticks
  uav_controllers::MpcFollower f(
    uav_controllers::FollowerParams{}, uav_controllers::MpcParams{}, noDrag(), 0.8, 0.4, kDead);
  const auto path = corner();
  f.setPath(path);
  Reference ref;
  const Flight m = fly(f, *path, ref, path->length());
  double at_lead = 0.0, at_now = 0.0;
  for (size_t i = 1; i + kLead + 1 < m.sp.size(); ++i) {
    // The motion's acceleration at setpoint k, from the velocities sent around it.
    auto motion = [&](size_t k) {
        return (m.sp[k + 1].velocity - m.sp[k - 1].velocity) / (2.0 * kDt);
      };
    at_lead = std::max(at_lead, (m.sp[i].acceleration - motion(i + kLead)).norm());
    at_now = std::max(at_now, (m.sp[i].acceleration - motion(i)).norm());
  }
  std::printf("dead time 0.2 s: acceleration sent against the motion's %d ticks later %.3f, "
    "at once %.3f m/s^2; offset %.3f m\n", kLead, at_lead, at_now, m.max_offset);
  EXPECT_LT(at_lead, 0.15);
  EXPECT_GT(at_now, 3.0 * at_lead);
  EXPECT_LE(m.max_offset, 0.15 * 1.083 + 0.01);
  EXPECT_LT(m.sp.back().acceleration.norm(), 0.01);
  EXPECT_EQ(f.fallbacks(), 0u);
}

TEST(MpcFollowerDeadTime, ModellingTheDeadTimeTracksADelayedVehicleCloser)
{
  // The corner flown by a vehicle that reaches the acceleration it is asked for 0.2 s late
  // (then with 0.05 s of lag): the model with the dead time against the first-order lag
  // alone (0.17 s, the fit before) and against no model.
  uav_controllers::MpcParams lag_only, dead;
  lag_only.accel_lag = 0.17;
  dead.accel_lag = 0.05;
  uav_controllers::MpcFollower none_f(
    uav_controllers::FollowerParams{}, uav_controllers::MpcParams{}, noDrag());
  uav_controllers::MpcFollower lag_f(uav_controllers::FollowerParams{}, lag_only, noDrag());
  uav_controllers::MpcFollower dead_f(
    uav_controllers::FollowerParams{}, dead, noDrag(), 0.8, 0.4, 0.2);
  const auto none = flyDelayedVehicle(none_f);
  const auto lag = flyDelayedVehicle(lag_f);
  const auto with = flyDelayedVehicle(dead_f);
  std::printf("vehicle to the position sent, rms (top speed): no model %.3f m (%.2f m/s), "
    "lag 0.17 s %.3f m (%.2f), dead time 0.2 s + lag 0.05 s %.3f m (%.2f)\n", none.first,
    none.second, lag.first, lag.second, with.first, with.second);
  EXPECT_LT(with.first, 0.7 * lag.first);
  EXPECT_LT(lag.first, none.first);
  EXPECT_LT(with.second, 1.5 * 1.03);
  EXPECT_EQ(dead_f.fallbacks(), 0u);
}

class MpcFollowerSolver : public ::testing::TestWithParam<double> {};

TEST_P(MpcFollowerSolver, KeepsSolvingAfterTheSolverFails)
{
  // 60 random paths spliced one after the other (climbs, stops short, uneven ticks). The QP
  // solver used to fail now and then here (qpOASES, a degenerate active set), and refused
  // every problem after its first failure until restarted; with its full linear
  // independence tests it does not fail. Without and with a dead time (the plan ahead of
  // the setpoints, restarted on splices).
  uav_controllers::MpcFollower f(
    uav_controllers::FollowerParams{}, uav_controllers::MpcParams{}, {}, 0.8, 0.4, GetParam());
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
      const auto sp = f.update(ref, std::min(stop, path->length()), vehicle, dt);
      ASSERT_TRUE(sp.position.allFinite() && sp.velocity.allFinite() &&
        sp.acceleration.allFinite());
      vehicle = sp.position;
    }
  }
  std::printf("%zu solves, %zu solver restarts, %zu fallbacks, worst %.1f ms\n", f.solves(),
    f.restarts(), f.fallbacks(), f.maxSolveSeconds() * 1e3);
  EXPECT_GT(f.solves(), 3000u);
  EXPECT_EQ(f.restarts(), 0u);
  EXPECT_EQ(f.fallbacks(), 0u);
  EXPECT_LT(f.maxSolveSeconds(), 0.05);  // within a 20 Hz tick, restarts included
}

INSTANTIATE_TEST_SUITE_P(DeadTime, MpcFollowerSolver, ::testing::Values(0.0, 0.2));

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

TEST(MpcFollowerDeadTime, ASplicedPathContinuesWithoutAJump)
{
  uav_controllers::MpcFollower f(
    uav_controllers::FollowerParams{}, uav_controllers::MpcParams{}, {}, 0.8, 0.4, 0.2);
  const auto path = corner();
  f.setPath(path);
  Reference ref;
  Vector3d vehicle = path->position(0.0);
  Setpoint last;
  for (int i = 0; i < 70; ++i) {
    last = f.update(ref, path->length(), vehicle, kDt);
    vehicle = last.position;
  }
  ASSERT_GT(ref.v, 1.0);
  auto pts = path->slice(ref.s, 6.0);
  pts.push_back({6.0, -6.0, 2.0});
  const auto next = polyline(pts);
  f.setPath(next);
  ref.s = 0.0;
  const auto sp = f.update(ref, next->length(), vehicle, kDt);
  EXPECT_LT((sp.position - last.position).norm(), last.velocity.norm() * kDt + 0.01);
  EXPECT_LT((sp.velocity - last.velocity).norm(), 0.1);
  EXPECT_LT((sp.acceleration - last.acceleration).norm(), 0.2);
}

TEST(MpcFollowerDeadTime, AfterAHoverANewPathStartsAtRestFromTheHoldPoint)
{
  // The server stops following (it hovers at the last setpoint, without calling the
  // follower), then sends a new path from that point at rest. The old plan, stopped only
  // up to the reference's deviation and dead_time ahead, must not carry over.
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "mpc_follower_hover_test", rclcpp::NodeOptions().parameter_overrides(
      {{"path_follower.mpc.dead_time", 0.2}, {"path_follower.mpc.accel_lag", 0.05}}));
  pluginlib::ClassLoader<PathFollower> loader{"uav_nav_core", "uav_nav_core::PathFollower"};
  auto f = loader.createSharedInstance("uav_controllers::MpcFollower");
  f->configure(node, "path_follower");
  const auto path = polyline({{0.0, 0.0, 2.0}, {20.0, 0.0, 2.0}});
  f->setPath(path);
  Reference ref;
  Setpoint sp;
  for (int i = 0; i < 80; ++i) {sp = f->update(ref, path->length(), sp.position, kDt);}
  ASSERT_GT(ref.v, 1.0);
  // Blocked ahead: brakes to a stop point; hovers once the reference is there.
  const double s_stop = ref.s + f->stoppingDistance(ref);
  while (ref.s < s_stop - 1e-6) {sp = f->update(ref, s_stop, sp.position, kDt);}
  const Vector3d hold = sp.position;
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  // From hover: a new path from the hold point, at rest, back the way it came.
  const auto back = polyline({hold, hold - Vector3d(10.0, 0.0, 0.0)});
  f->setPath(back);
  Reference r2;
  r2.yaw = sp.yaw;
  const Setpoint first = f->update(r2, back->length(), hold, kDt);
  EXPECT_LT((first.position - hold).norm(), 0.01);
  EXPECT_LT(first.velocity.norm(), 0.05);
  EXPECT_LT(first.acceleration.norm(), 0.3);
  double top = 0.0;
  sp = first;
  for (int i = 0; i < 200; ++i) {
    sp = f->update(r2, back->length(), sp.position, kDt);
    top = std::max(top, sp.velocity.norm());
  }
  EXPECT_LE(top, 1.5 + 0.05);
}

TEST(MpcFollowerDeadTime, AHardBrakeAheadDoesNotStartThePlanBackwards)
{
  // A path entered at speed with its stop point just ahead (a block found right in front).
  // With a dead time the plan starts dead_time ahead, where the jerk-limited reference is
  // braking at its speed lost per tick: far beyond what the MPC can take back under its
  // jerk limit. A plan started with that acceleration flew backwards (in SITL: 2 m/s the
  // wrong way). The setpoints must come to rest near the stop point.
  uav_controllers::MpcParams mp;
  mp.accel_lag = 0.05;
  uav_controllers::MpcFollower f(uav_controllers::FollowerParams{}, mp, {}, 0.8, 0.4, 0.2);
  const auto path = polyline({{0.0, 0.0, 2.0}, {0.0, -10.0, 2.0}});
  double worst_back = 0.0, worst_past = 0.0;
  for (double entry : {0.6, 0.95, 1.2, 1.5}) {
    for (double stop : {0.0, 0.2, 0.4}) {
      f.setPath(path);  // far from the last plan: starts on the reference
      Reference ref;
      ref.v = entry;
      Vector3d vehicle = path->position(0.0);
      for (int i = 0; i < 80; ++i) {
        const auto sp = f.update(ref, stop, vehicle, kDt);
        vehicle = sp.position;
        worst_back = std::max(worst_back, sp.velocity.y());  // the path goes -y
        worst_past = std::max(worst_past, -sp.position.y() - stop);
      }
      EXPECT_LT((vehicle - path->position(stop)).norm(), 0.02);
      // Away again, so the next case starts a new plan.
      f.setPath(polyline({{50.0, 50.0, 2.0}, {51.0, 50.0, 2.0}}));
      Reference far;
      f.update(far, 1.0, {50.0, 50.0, 2.0}, kDt);
    }
  }
  std::printf("entries 0.6-1.5 m/s, stops 0-0.4 m ahead: at most %.2f m/s backwards, %.2f m "
    "past the stop\n", worst_back, worst_past);
  EXPECT_LT(worst_back, 0.15);
  EXPECT_LT(worst_past, 0.15);
  EXPECT_EQ(f.fallbacks(), 0u);
}

TEST(MpcFollowerSolverLimit, ASolveCutShortGoesOnWithTheLastPlan)
{
  // A solve stopped at max_iterations (or failed) goes on with the last plan's jerks, for
  // up to 0.3 s, instead of jumping to the jerk-limited setpoint: the acceleration sent
  // still changes by at most the jerk limit per tick. Here the limit is so low that most
  // solves around the corner are cut short.
  uav_controllers::MpcParams mp;
  mp.accel_lag = 0.05;
  mp.max_iterations = 5;
  uav_controllers::MpcFollower f(uav_controllers::FollowerParams{}, mp, {}, 0.8, 0.4, 0.2);
  const auto path = corner();
  f.setPath(path);
  Reference ref;
  Vector3d vehicle = path->position(0.0);
  Vector3d prev_a = Vector3d::Zero();
  double max_da = 0.0;
  for (int i = 0; i < 600; ++i) {
    const auto sp = f.update(ref, path->length(), vehicle, kDt);
    ASSERT_TRUE(sp.position.allFinite() && sp.acceleration.allFinite());
    max_da = std::max(max_da, (sp.acceleration - prev_a).norm());
    prev_a = sp.acceleration;
    vehicle = sp.position;
    if (ref.s >= path->length() - 1e-9 && ref.v == 0.0 && sp.velocity.norm() < 0.01) {break;}
  }
  std::printf("%zu of %zu solves cut short: %zu ticks on the last plan, %zu on the jerk-limited "
    "setpoint, acceleration sent changed by %.2f m/s^2 per tick at most\n", f.limited(),
    f.solves(), f.held(), f.fallbacks(), max_da);
  EXPECT_GT(f.held(), 10u);
  EXPECT_LT(max_da, std::sqrt(3.0) * mp.max_jerk * kDt);
  EXPECT_LT((vehicle - path->position(path->length())).norm(), 0.02);
}

TEST(MpcFollowerSolver, BrakingForBlocksThatJumpCloseKeepsTheSolverWorking)
{
  // As in SITL around a moving object: paths cut short by a stop point that jumps close
  // while braking, then a new path spliced on, with nav.yaml's settings. qpOASES used to
  // fail on ~0.3 % of these solves, even restarted cold ("abnormal termination due to TQ
  // factorisation": a degenerate active set); with its full linear independence tests, not
  // once.
  uav_controllers::FollowerParams fp;
  uav_controllers::MpcParams mp;
  mp.accel_lag = 0.05;
  mp.max_iterations = 150;
  uav_controllers::MpcFollower f(fp, mp, {}, 0.8, 0.4, 0.2);
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Vector3d vehicle(0.0, 0.0, 2.0);
  Reference ref;
  for (int seg = 0; seg < 60; ++seg) {
    std::vector<Vector3d> pts{vehicle};
    Vector3d p = vehicle;
    const Vector3d dir = Vector3d(u(rng), u(rng), 0.2 * u(rng)).normalized();
    for (int i = 0; i < 6; ++i) {
      p += 2.0 * dir + Vector3d(0.8 * u(rng), 0.8 * u(rng), 0.3 * u(rng));
      pts.push_back(p);
    }
    const auto path = polyline(pts);
    f.setPath(path);
    ref.s = 0.0;
    double stop = path->length();
    const int ticks = 15 + static_cast<int>(30 * (1.0 + u(rng)));
    const int block_at = static_cast<int>(ticks * (0.3 + 0.25 * (1.0 + u(rng))));
    for (int t = 0; t < ticks; ++t) {
      if (t == block_at || (t > block_at && u(rng) > 0.8)) {
        stop = std::max(ref.s, ref.s + 1.5 * (1.0 + u(rng)) - 0.5);
      }
      const auto sp = f.update(ref, std::min(stop, path->length()), vehicle, kDt + 0.005 * u(rng));
      ASSERT_TRUE(sp.position.allFinite() && sp.acceleration.allFinite());
      vehicle = sp.position;
    }
  }
  std::printf("%zu solves: %zu restarts, %zu cut short, %zu held, %zu fallbacks, worst %.1f ms\n",
    f.solves(), f.restarts(), f.limited(), f.held(), f.fallbacks(), f.maxSolveSeconds() * 1e3);
  EXPECT_GT(f.solves(), 2000u);
  EXPECT_EQ(f.restarts(), 0u);
  EXPECT_EQ(f.fallbacks(), 0u);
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
