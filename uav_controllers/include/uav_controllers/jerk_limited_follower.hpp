// Path follower plugin: a reference moves along the path with a speed profile (corner speeds
// from a lateral acceleration limit, braking to every slower point ahead) and jerk-limited
// acceleration; PX4 gets the reference position with velocity and acceleration feed-forward,
// so the vehicle flies through the waypoints without stopping. The nose (and the front
// camera) faces the direction of travel: the yaw turns, rate limited, toward the path
// direction a moment ahead, and the reference slows down, or does not start, while the yaw
// is more than heading_tolerance off it. The reference also slows down, then waits, when
// the vehicle lags behind.
//
// Parameters (under "<name>."), all of them can be changed at runtime with `ros2 param set`;
// the new limits apply from the next control tick, the current path included:
//   max_speed [m/s], max_accel [m/s^2], max_lateral_accel [m/s^2], max_jerk [m/s^3],
//   corner_deviation [m],
//   max_yaw_rate [rad/s], heading_tolerance [rad], yaw_lookahead [s], tracking_lag_soft [m],
//   tracking_lag_max [m]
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
  // [rad] full speed with the yaw within this of the path direction, slowing down to a stop
  // at twice it (a path starting behind the vehicle: it turns on the spot first); 0: off.
  double heading_tolerance{0.35};
  double yaw_lookahead{0.5};  // [s] the yaw aims at the path direction this far ahead
  double lag_soft{1.0};      // [m] the reference slows down above this distance from the vehicle
  double lag_max{2.0};       // [m] ... and waits for it at this distance
  // PX4's position gain (MPC_XY_P): PX4 flies at the velocity sent plus this times the
  // distance to the position sent. A vehicle that fell behind while accelerating would catch
  // up above max_speed; the velocity sent can be lowered so that the sum stays within it.
  // 0: off (the default: it helped little in SITL, see the README).
  double px4_position_gain{0.0};
};

// Empty string if p is usable, otherwise what is wrong with it.
std::string validate(const FollowerParams & p);

// The fraction of the speed limit allowed with the yaw `error` [rad] off the path
// direction: 1 within `tolerance`, falling linearly to 0 at twice it. 1 for tolerance 0.
double headingSpeedScale(double error, double tolerance);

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
  void setSpeedCaps(const std::vector<double> & caps) override;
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
  std::vector<double> caps_;  // setSpeedCaps, for the current path
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_handle_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_handle_;
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__JERK_LIMITED_FOLLOWER_HPP_
