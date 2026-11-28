// Path follower plugin: a reference moves along the path with a speed profile (corner speeds
// from a lateral acceleration limit, braking to every slower point ahead) and jerk-limited
// acceleration; PX4 gets the reference position with velocity and acceleration feed-forward,
// so the vehicle flies through the waypoints without stopping. The yaw follows the path
// tangent, rate limited. The reference slows down, then waits, when the vehicle lags behind.
//
// Parameters (under "<name>."), all of them can be changed at runtime with `ros2 param set`;
// the new limits apply from the next control tick, the current path included:
//   max_speed [m/s], max_accel [m/s^2], max_lateral_accel [m/s^2], max_jerk [m/s^3],
//   max_yaw_rate [rad/s], tracking_lag_soft [m], tracking_lag_max [m]
#ifndef UAV_CONTROLLERS__JERK_LIMITED_FOLLOWER_HPP_
#define UAV_CONTROLLERS__JERK_LIMITED_FOLLOWER_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/logger.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>

#include "uav_controllers/speed_profile.hpp"
#include "uav_nav_core/path_follower.hpp"

namespace uav_controllers
{

struct FollowerParams
{
  Limits limits;
  double max_yaw_rate{1.0};  // [rad/s]
  double lag_soft{1.0};      // [m] the reference slows down above this distance from the vehicle
  double lag_max{2.0};       // [m] ... and waits for it at this distance
};

// Empty string if p is usable, otherwise what is wrong with it.
std::string validate(const FollowerParams & p);

class JerkLimitedFollower : public uav_nav_core::PathFollower
{
public:
  JerkLimitedFollower() = default;
  // Without ROS (tests): fixed parameters, no parameter callbacks.
  explicit JerkLimitedFollower(const FollowerParams & params);

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) override;
  void cleanup() override;
  void setPath(const std::shared_ptr<const uav_nav_core::ArcLengthPath> & path) override;
  uav_nav_core::Setpoint update(
    uav_nav_core::Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position,
    double dt) override;
  double stoppingDistance(const uav_nav_core::Reference & ref) const override;

  const FollowerParams & params() const {return params_;}

private:
  // Parameter callbacks: reject unusable values, then apply them.
  rcl_interfaces::msg::SetParametersResult validateChange(
    const std::vector<rclcpp::Parameter> & changed) const;
  void applyChange(const std::vector<rclcpp::Parameter> & changed);
  // Reads the parameters named "<name_>.*" in `changed` into p; returns false if none.
  bool assign(const std::vector<rclcpp::Parameter> & changed, FollowerParams & p) const;

  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("JerkLimitedFollower")};
  FollowerParams params_;
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  SpeedProfile profile_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_handle_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_handle_;
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__JERK_LIMITED_FOLLOWER_HPP_
