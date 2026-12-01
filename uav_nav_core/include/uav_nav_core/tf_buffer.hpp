// tf2_ros::Buffer whose asynchronous waitForTransform never throws from inside tf2.
//
// tf2_ros::Buffer::waitForTransform (what tf2_ros::MessageFilter uses) calls lookupTransform
// without a try, both right away (the transform is already there) and from tf2's request
// callback, which runs in the thread that adds the transform (the TransformListener's). When
// the buffer is cleared in between, after a jump back in sim time (a second simulation
// publishing an old /clock), that lookup throws ("Static cache is empty") out of the
// subscription callback and the whole component container aborts.
//
// TfBuffer does the same thing with each such lookup in a try: a failed lookup ends the
// request with that exception in its future, as a timeout does, and the message filter drops
// the message. Use it as the MessageFilter's BufferT:
//   tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2, uav_nav_core::TfBuffer>
#ifndef UAV_NAV_CORE__TF_BUFFER_HPP_
#define UAV_NAV_CORE__TF_BUFFER_HPP_

#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/create_timer_interface.hpp>

namespace uav_nav_core
{

class TfBuffer : public tf2_ros::Buffer
{
public:
  // `timers` also becomes the base Buffer's timer interface.
  TfBuffer(rclcpp::Clock::SharedPtr clock, tf2_ros::CreateTimerInterface::SharedPtr timers);

  using tf2_ros::Buffer::waitForTransform;
  tf2_ros::TransformStampedFuture waitForTransform(
    const std::string & target_frame, const std::string & source_frame,
    const tf2::TimePoint & time, const tf2::Duration & timeout,
    tf2_ros::TransformReadyCallback callback) override;
  void cancel(const tf2_ros::TransformStampedFuture & ts_future) override;

  // Lookups that failed after tf2 had reported the transform available (since construction).
  size_t failedLookups() const {return failed_lookups_;}

private:
  using Promise = std::promise<geometry_msgs::msg::TransformStamped>;
  // Sets the transform, or the lookup's exception, in the promise.
  void fulfil(
    Promise & promise, const std::string & target, const std::string & source,
    const tf2::TimePoint & time);
  void onTimeout(
    const tf2_ros::TimerHandle & timer, std::shared_ptr<Promise> promise,
    tf2_ros::TransformStampedFuture future, tf2_ros::TransformReadyCallback callback);

  rclcpp::Clock::SharedPtr clock_;
  tf2_ros::CreateTimerInterface::SharedPtr timers_;
  std::mutex mutex_;  // timer_to_request_
  std::unordered_map<tf2_ros::TimerHandle, tf2::TransformableRequestHandle> timer_to_request_;
  std::atomic<size_t> failed_lookups_{0};
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__TF_BUFFER_HPP_
