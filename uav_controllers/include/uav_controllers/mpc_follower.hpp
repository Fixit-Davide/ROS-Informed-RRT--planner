// Path follower plugin: the jerk-limited follower's reference, smoothed in 3D by a point-mass
// MPC (PointMassMpc).
//
// The jerk-limited follower moves the reference along the path as before (speed profile,
// corner speeds, stop point, heading, lag guard): the controller server's stop points,
// splicing and block checks keep working on it. Each tick its motion over the next
// horizon_steps * step seconds is rolled out, and the MPC plans a 3D trajectory of a point
// mass that tracks it within max_deviation, with bounded speed, tilt (horizontal
// acceleration), vertical acceleration and jerk in every axis. PX4 gets that trajectory's
// position, velocity and acceleration.
//
// What it adds over the jerk-limited follower alone: the reference turns the path's corners
// as a feasible motion, with the acceleration toward the inside of the turn as feed-forward,
// instead of a velocity that changes direction from one tick to the next with only the
// along-path acceleration; and it starts that turn before the corner (it sees the reference
// ahead). PX4 still closes the loop (position, velocity, attitude); this is the stage before
// a feedback MPC.
//
// If the solver fails, the tick sends the jerk-limited setpoint and the MPC restarts from it.
//
// Parameters (under "<name>."): all of JerkLimitedFollower's (runtime), and under
// "<name>.mpc." (read at configure): horizon_steps, step [s], weight_position,
// weight_velocity, weight_accel, weight_jerk, terminal_weight, max_deviation [m],
// max_tilt [rad], max_vertical_accel [m/s^2], max_jerk [m/s^3].
#ifndef UAV_CONTROLLERS__MPC_FOLLOWER_HPP_
#define UAV_CONTROLLERS__MPC_FOLLOWER_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/logger.hpp>

#include "uav_controllers/jerk_limited_follower.hpp"
#include "uav_controllers/point_mass_mpc.hpp"
#include "uav_nav_core/path_follower.hpp"

namespace uav_controllers
{

class MpcFollower : public uav_nav_core::PathFollower
{
public:
  MpcFollower() = default;
  // Without ROS (tests): fixed parameters.
  MpcFollower(const FollowerParams & follower, const MpcParams & mpc);

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) override;
  void cleanup() override;
  void setPath(const std::shared_ptr<const uav_nav_core::ArcLengthPath> & path) override;
  uav_nav_core::Setpoint update(
    uav_nav_core::Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position,
    double dt) override;
  double stoppingDistance(const uav_nav_core::Reference & ref) const override;

  // Statistics since configure.
  size_t solves() const {return solves_;}
  size_t fallbacks() const {return fallbacks_;}
  size_t restarts() const {return restarts_;}
  double maxSolveSeconds() const {return max_solve_s_;}
  // The last plan (horizon_steps states), empty after a fallback.
  const std::vector<PointState> & predicted() const {return predicted_;}

private:
  MpcBounds bounds() const;
  // The jerk-limited reference over the horizon, from `ref` (not moved).
  std::vector<PointState> rollout(const uav_nav_core::Reference & ref, double s_stop);
  PointState nominalState(const uav_nav_core::Reference & ref) const;

  rclcpp::Logger logger_{rclcpp::get_logger("MpcFollower")};
  JerkLimitedFollower nominal_;  // also rolls the reference out (update() only moves the ref)
  std::unique_ptr<PointMassMpc> mpc_;
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  std::optional<PointState> state_;  // the trajectory sent to PX4, where it is now
  bool check_continuity_{false};
  std::vector<PointState> predicted_;
  size_t solves_{0}, fallbacks_{0}, restarts_{0};
  double max_solve_s_{0.0};
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__MPC_FOLLOWER_HPP_
