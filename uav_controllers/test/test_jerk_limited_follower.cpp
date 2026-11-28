// The follower loaded through pluginlib and configured on a lifecycle node, as the controller
// server does, then driven tick by tick against a vehicle that tracks the setpoint exactly.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "uav_nav_core/path_follower.hpp"

using uav_nav_core::ArcLengthPath;
using uav_nav_core::PathFollower;
using uav_nav_core::Reference;
using Eigen::Vector3d;

namespace
{

std::shared_ptr<const ArcLengthPath> straight(double length)
{
  std::vector<Vector3d> pts;
  for (double x = 0.0; x <= length + 1e-9; x += 1.0) {pts.emplace_back(x, 0.0, 2.0);}
  return std::make_shared<const ArcLengthPath>(pts);
}

struct FlightStats
{
  int steps{0};
  double max_v{0.0}, max_dv{0.0};
};

// Ticks at 20 Hz until the reference stops at s_stop (or 4000 ticks).
FlightStats fly(PathFollower & f, Reference & ref, double s_stop, double dt = 0.05)
{
  FlightStats r;
  double prev_v = ref.v;
  Vector3d vehicle(ref.s, 0.0, 2.0);
  while (r.steps < 4000) {
    const auto sp = f.update(ref, s_stop, vehicle, dt);
    vehicle = sp.position;
    r.max_v = std::max(r.max_v, ref.v);
    r.max_dv = std::max(r.max_dv, std::abs(ref.v - prev_v));
    prev_v = ref.v;
    ++r.steps;
    if (ref.s >= s_stop - 1e-9 && sp.velocity.isZero()) {break;}
  }
  return r;
}

}  // namespace

class Follower : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("follower_test");
    node_->declare_parameter("path_follower.max_speed", 2.0);
    follower_ = loader_.createSharedInstance("uav_controllers::JerkLimitedFollower");
    follower_->configure(node_, "path_follower");
  }

  pluginlib::ClassLoader<PathFollower> loader_{"uav_nav_core", "uav_nav_core::PathFollower"};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  PathFollower::Ptr follower_;
};

TEST_F(Follower, ReachesTheEndAtRestWithinTheLimits)
{
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.max_accel").as_double(), 1.0);
  const auto path = straight(12.0);
  follower_->setPath(path);
  Reference ref;
  const FlightStats r = fly(*follower_, ref, path->length());
  EXPECT_DOUBLE_EQ(ref.s, 12.0);
  EXPECT_LE(r.max_v, 2.0 + 1e-9);
  // Acceleration within [-2a, a] at a = 1 m/s^2.
  EXPECT_LE(r.max_dv, 2.0 * 1.0 * 0.05 + 1e-9);
  // 12 m at 2 m/s with 1 m/s^2: 8 s without a jerk limit; the 2 m/s^3 ramps and the
  // creep over the last centimetres add about 2 s.
  EXPECT_NEAR(r.steps * 0.05, 10.0, 0.5);
}

TEST_F(Follower, StopsAtTheStopPointBeforeTheEnd)
{
  follower_->setPath(straight(20.0));
  Reference ref;
  fly(*follower_, ref, 6.0);
  EXPECT_NEAR(ref.s, 6.0, 1e-9);

  // Stopping distance at speed v is v^2 / (2 a).
  Reference moving;
  moving.v = 2.0;
  EXPECT_DOUBLE_EQ(follower_->stoppingDistance(moving), 2.0);
}

TEST_F(Follower, LimitsChangeAtRuntime)
{
  const auto path = straight(30.0);
  follower_->setPath(path);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("path_follower.max_speed", 1.0)).successful);
  Reference ref;
  const FlightStats r = fly(*follower_, ref, path->length());
  EXPECT_LE(r.max_v, 1.0 + 1e-9);
  EXPECT_GT(r.max_v, 0.99);

  // Unusable values are rejected and the old ones stay.
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("path_follower.max_accel", -1.0)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("path_follower.max_speed", 0.0)).successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("path_follower.tracking_lag_max", 0.5)).successful);
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("path_follower.max_jerk", 1)).successful);
  EXPECT_DOUBLE_EQ(node_->get_parameter("path_follower.max_accel").as_double(), 1.0);
  // Parameters of other components are not the follower's business.
  node_->declare_parameter("unrelated", 1.0);
  EXPECT_TRUE(node_->set_parameter(rclcpp::Parameter("unrelated", -1.0)).successful);
}

TEST_F(Follower, WaitsForAVehicleThatLagsBehind)
{
  follower_->setPath(straight(20.0));
  Reference ref;
  ref.s = 5.0;
  ref.v = 1.0;
  // The vehicle stays 3 m behind the reference: past tracking_lag_max (2 m), it must wait.
  for (int i = 0; i < 40; ++i) {follower_->update(ref, 20.0, Vector3d(2.0, 0.0, 2.0), 0.05);}
  EXPECT_LT(ref.v, 1e-9);
  EXPECT_LT(ref.s, 5.5);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
