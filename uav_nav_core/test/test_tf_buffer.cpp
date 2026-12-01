// TfBuffer: a lookup that fails after tf2 reported the transform available (the buffer was
// cleared in between, after a jump back in sim time) fails that request instead of throwing
// out of waitForTransform or out of the thread adding transforms. The clearing race is
// reproduced deterministically with a lookupTransform that throws (TfBuffer calls the virtual
// overload; tf2_ros::Buffer calls BufferCore's directly, so it cannot be shown failing here).
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/create_timer_ros.hpp>

#include "uav_nav_core/tf_buffer.hpp"

namespace
{

// What lookupTransform does right after the buffer was cleared.
template<typename BufferT>
class ClearedOnLookup : public BufferT
{
public:
  template<typename ... Args>
  explicit ClearedOnLookup(Args &&... args)
  : BufferT(std::forward<Args>(args)...) {}

  using BufferT::lookupTransform;
  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source, const tf2::TimePoint & time,
    const tf2::Duration timeout) const override
  {
    if (cleared) {throw tf2::LookupException("Static cache is empty");}
    return BufferT::lookupTransform(target, source, time, timeout);
  }
  bool cleared{false};
};

geometry_msgs::msg::TransformStamped transform(double stamp)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = "map";
  t.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
  t.child_frame_id = "lidar";
  t.transform.rotation.w = 1.0;
  return t;
}

class TfBufferTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("tf_buffer_test");
    timers_ = std::make_shared<tf2_ros::CreateTimerROS>(
      node_->get_node_base_interface(), node_->get_node_timers_interface());
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::CreateTimerROS> timers_;
};

}  // namespace

TEST_F(TfBufferTest, ImmediateLookupFailureFailsTheRequest)
{
  ClearedOnLookup<uav_nav_core::TfBuffer> buffer(node_->get_clock(), timers_);
  buffer.setTransform(transform(1.0), "test");
  buffer.cleared = true;
  int called = 0;
  std::optional<tf2_ros::TransformStampedFuture> future;
  ASSERT_NO_THROW(
    future.emplace(buffer.waitForTransform(
      "map", "lidar", tf2::timeFromSec(1.0), tf2::durationFromSec(1.0),
      [&](const tf2_ros::TransformStampedFuture &) {++called;})));
  EXPECT_EQ(called, 1);
  EXPECT_THROW(future->get(), tf2::LookupException);
  EXPECT_EQ(buffer.failedLookups(), 1u);
}

TEST_F(TfBufferTest, LookupFailureInTheListenerThreadFailsTheRequest)
{
  ClearedOnLookup<uav_nav_core::TfBuffer> buffer(node_->get_clock(), timers_);
  buffer.setTransform(transform(1.0), "test");
  int called = 0;
  // Not there yet at t = 2: pending until a transform arrives.
  auto future = buffer.waitForTransform(
    "map", "lidar", tf2::timeFromSec(2.0), tf2::durationFromSec(10.0),
    [&](const tf2_ros::TransformStampedFuture &) {++called;});
  EXPECT_EQ(called, 0);
  buffer.cleared = true;
  // The listener adds the transform; tf2 answers the request in this call.
  ASSERT_NO_THROW(buffer.setTransform(transform(3.0), "test"));
  EXPECT_EQ(called, 1);
  EXPECT_THROW(future.get(), tf2::LookupException);
}

TEST_F(TfBufferTest, TransformsStillArrive)
{
  uav_nav_core::TfBuffer buffer(node_->get_clock(), timers_);
  buffer.setTransform(transform(1.0), "test");
  int called = 0;
  auto now = buffer.waitForTransform(
    "map", "lidar", tf2::timeFromSec(1.0), tf2::durationFromSec(1.0),
    [&](const tf2_ros::TransformStampedFuture &) {++called;});
  EXPECT_EQ(called, 1);
  EXPECT_EQ(now.get().child_frame_id, "lidar");
  auto later = buffer.waitForTransform(
    "map", "lidar", tf2::timeFromSec(2.0), tf2::durationFromSec(10.0),
    [&](const tf2_ros::TransformStampedFuture &) {++called;});
  buffer.setTransform(transform(3.0), "test");
  EXPECT_EQ(called, 2);
  EXPECT_EQ(later.get().header.frame_id, "map");
}

TEST_F(TfBufferTest, RequestsTimeOut)
{
  uav_nav_core::TfBuffer buffer(node_->get_clock(), timers_);
  buffer.setTransform(transform(1.0), "test");
  bool called = false;
  auto future = buffer.waitForTransform(
    "map", "lidar", tf2::timeFromSec(2.0), tf2::durationFromSec(0.05),
    [&](const tf2_ros::TransformStampedFuture &) {called = true;});
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node_);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!called && std::chrono::steady_clock::now() < end) {
    exec.spin_some(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(called);
  EXPECT_THROW(future.get(), tf2::TimeoutException);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
