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
// The vehicle's own numbers (the rotors' constants as in the Gazebo model, the mass) set the
// thrust it has, so the acceleration limits are the motors' (a thrust range, coupled with the
// tilt) rather than fixed per axis, and the rotor drag at a given speed. PX4 is sent the
// acceleration plus that drag as feed-forward, so its velocity integrator does not have to
// find it. The MPC also models PX4's lag in reaching an acceleration (mpc.accel_lag): the
// position and velocity sent are where the vehicle will be, the acceleration sent leads.
//
// If the solver fails, the tick sends the jerk-limited setpoint and the MPC restarts from it.
//
// Parameters (under "<name>."): all of JerkLimitedFollower's (runtime); under "<name>.mpc."
// (read at configure): horizon_steps, step [s], weight_position, weight_velocity,
// weight_accel, weight_jerk, terminal_weight, max_deviation [m], max_tilt [rad],
// max_jerk [m/s^3], accel_lag [s], max_thrust_ratio and min_thrust_ratio (of the most
// thrust); under "<name>.vehicle." (read at configure): mass [kg], rotors, motor_constant
// [N s^2], max_rotor_speed [rad/s], rotor_drag_coefficient [N s / m per rad/s].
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

// The multicopter, with the constants of Gazebo's MulticopterMotorModel (rotor thrust
// motor_constant * omega^2, drag rotor_drag_coefficient * omega * horizontal speed).
// Defaults: PX4's x500 with the lidar and camera of sim/models/x500_lidar_3d.
struct VehicleParams
{
  double mass{2.1843};                  // [kg] 2.0 body + 4 x 0.0161 rotors + 0.05 + 0.07
  int rotors{4};
  double motor_constant{8.54858e-06};   // [N s^2]
  double max_rotor_speed{1000.0};       // [rad/s]
  double rotor_drag_coefficient{8.06428e-05};

  double maxThrust() const;     // [N] all rotors at max_rotor_speed
  double hoverRotorSpeed() const;  // [rad/s]
  // Horizontal drag acceleration per m/s of speed near hover [1/s].
  double drag() const;
};

// Empty string if v is usable, otherwise what is wrong with it.
std::string validate(const VehicleParams & v);

class MpcFollower : public uav_nav_core::PathFollower
{
public:
  MpcFollower() = default;
  // Without ROS (tests): fixed parameters. mpc.drag is set from the vehicle.
  MpcFollower(
    const FollowerParams & follower, const MpcParams & mpc, const VehicleParams & vehicle = {},
    double max_thrust_ratio = 0.8, double min_thrust_ratio = 0.4);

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
  void setup(const MpcParams & mpc);
  MpcBounds bounds() const;
  // The jerk-limited reference over the horizon, from `ref` (not moved).
  std::vector<PointState> rollout(const uav_nav_core::Reference & ref, double s_stop);
  PointState nominalState(const uav_nav_core::Reference & ref) const;

  rclcpp::Logger logger_{rclcpp::get_logger("MpcFollower")};
  JerkLimitedFollower nominal_;  // also rolls the reference out (update() only moves the ref)
  std::unique_ptr<PointMassMpc> mpc_;
  VehicleParams vehicle_;
  double max_thrust_ratio_{0.8}, min_thrust_ratio_{0.4};
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  std::optional<PointState> state_;  // the trajectory sent to PX4, where it is now
  bool check_continuity_{false};
  std::vector<PointState> predicted_;
  size_t solves_{0}, fallbacks_{0}, restarts_{0};
  double max_solve_s_{0.0};
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__MPC_FOLLOWER_HPP_
