#include "uav_nav_core/tf_buffer.hpp"

#include <exception>
#include <utility>

#include <tf2/exceptions.hpp>

namespace uav_nav_core
{

TfBuffer::TfBuffer(
  rclcpp::Clock::SharedPtr clock, tf2_ros::CreateTimerInterface::SharedPtr timers)
: tf2_ros::Buffer(clock), clock_(std::move(clock)), timers_(std::move(timers))
{
  setCreateTimerInterface(timers_);
}

void TfBuffer::fulfil(
  Promise & promise, const std::string & target, const std::string & source,
  const tf2::TimePoint & time)
{
  try {
    promise.set_value(lookupTransform(target, source, time, tf2::Duration(0)));
  } catch (const std::exception &) {
    // Cleared since tf2 found it (a jump back in sim time): fail this request only.
    ++failed_lookups_;
    promise.set_exception(std::current_exception());
  }
}

tf2_ros::TransformStampedFuture TfBuffer::waitForTransform(
  const std::string & target_frame, const std::string & source_frame,
  const tf2::TimePoint & time, const tf2::Duration & timeout,
  tf2_ros::TransformReadyCallback callback)
{
  if (!timers_) {
    throw tf2_ros::CreateTimerInterfaceException(
      "timer interface not set before call to waitForTransform");
  }
  auto promise = std::make_shared<Promise>();
  tf2_ros::TransformStampedFuture future(promise->get_future());

  // Called by tf2 (in the thread adding a transform) once the transform is there or will
  // never be.
  auto cb = [this, promise, callback, future](
    tf2::TransformableRequestHandle request, const std::string & target,
    const std::string & source, tf2::TimePoint t, tf2::TransformableResult result) {
      bool timed_out = true;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = timer_to_request_.begin(); it != timer_to_request_.end(); ++it) {
          if (it->second == request) {
            timers_->remove(it->first);
            timer_to_request_.erase(it);
            timed_out = false;
            break;
          }
        }
      }
      if (timed_out) {return;}  // onTimeout answered it
      if (result == tf2::TransformAvailable) {
        fulfil(*promise, target, source, t);
      } else {
        promise->set_exception(
          std::make_exception_ptr(
            tf2::LookupException("Failed to transform from " + source + " to " + target)));
      }
      callback(future);
    };

  bool call_now = false;
  {
    // Held across the request so tf2's callback cannot run before its timer is recorded.
    std::lock_guard<std::mutex> lock(mutex_);
    const auto handle = addTransformableRequest(cb, target_frame, source_frame, time);
    future.setHandle(handle);
    if (handle == 0) {
      // Transformable right away.
      fulfil(*promise, target_frame, source_frame, time);
      call_now = true;
    } else if (handle == 0xffffffffffffffffULL) {
      // Never transformable (too old for the buffer).
      promise->set_exception(
        std::make_exception_ptr(
          tf2::LookupException(
            "Failed to transform from " + source_frame + " to " + target_frame)));
      call_now = true;
    } else {
      const auto timer = timers_->createTimer(
        clock_, timeout,
        [this, promise, future, callback](const tf2_ros::TimerHandle & h) {
          onTimeout(h, promise, future, callback);
        });
      timer_to_request_[timer] = handle;
    }
  }
  if (call_now) {callback(future);}
  return future;
}

void TfBuffer::onTimeout(
  const tf2_ros::TimerHandle & timer, std::shared_ptr<Promise> promise,
  tf2_ros::TransformStampedFuture future, tf2_ros::TransformReadyCallback callback)
{
  tf2::TransformableRequestHandle request = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = timer_to_request_.find(timer);
    if (it == timer_to_request_.end()) {return;}  // already answered or canceled
    request = it->second;
    timer_to_request_.erase(it);
    timers_->remove(timer);
  }
  cancelTransformableRequest(request);
  promise->set_exception(
    std::make_exception_ptr(tf2::TimeoutException("Timed out waiting for transform")));
  callback(future);
}

void TfBuffer::cancel(const tf2_ros::TransformStampedFuture & ts_future)
{
  const auto request = ts_future.getHandle();
  cancelTransformableRequest(request);
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto it = timer_to_request_.begin(); it != timer_to_request_.end(); ++it) {
    if (it->second == request) {
      timers_->remove(it->first);
      timer_to_request_.erase(it);
      break;
    }
  }
}

}  // namespace uav_nav_core
