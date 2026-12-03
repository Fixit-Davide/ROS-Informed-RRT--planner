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
// find it. The MPC also models PX4's delay in reaching an acceleration: a dead time
// (mpc.dead_time), then a first-order lag (mpc.accel_lag). The plan runs dead_time ahead of
// the setpoints: each tick the MPC plans from where the vehicle will be once the
// accelerations already sent have reached it, and the acceleration it picks is sent now, to
// arrive dead_time later. The position and velocity sent are where the vehicle will be now,
// from the plan as it was dead_time ago (they lag the plan, the acceleration leads it).
//
// If the solver fails (or stops at mpc.max_iterations), the tick goes on with the last plan's
// jerks, for at most 0.3 s; after that it sends the jerk-limited setpoint and the MPC
// restarts from it.
//
// Parameters (under "<name>."): all of JerkLimitedFollower's (runtime); under "<name>.mpc."
// (read at configure): horizon_steps, step [s], weight_position, weight_velocity,
// weight_accel, weight_jerk, terminal_weight, max_deviation [m], max_tilt [rad],
// max_jerk [m/s^3], accel_lag [s], dead_time [s], max_iterations, max_thrust_ratio and
// min_thrust_ratio (of
// the most thrust); under "<name>.vehicle." (read at configure): mass [kg], rotors,
// motor_constant [N s^2], max_rotor_speed [rad/s], rotor_drag_coefficient [N s / m per
// rad/s].
#ifndef UAV_CONTROLLERS__MPC_FOLLOWER_HPP_
#define UAV_CONTROLLERS__MPC_FOLLOWER_HPP_

#include <deque>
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
    double max_thrust_ratio = 0.8, double min_thrust_ratio = 0.4, double dead_time = 0.0);

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) override;
  void cleanup() override;
  void setPath(const std::shared_ptr<const uav_nav_core::ArcLengthPath> & path) override;
  void setSpeedCaps(const std::vector<double> & caps) override {nominal_.setSpeedCaps(caps);}
  uav_nav_core::Setpoint update(
    uav_nav_core::Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position,
    double dt) override;
  double stoppingDistance(const uav_nav_core::Reference & ref) const override;

  // Statistics since configure.
  size_t solves() const {return solves_;}
  // Ticks sent the jerk-limited setpoint (the MPC failed with no plan to go on with).
  size_t fallbacks() const {return fallbacks_;}
  // Ticks that went on with the last plan (the solve failed or stopped at max_iterations).
  size_t held() const {return held_;}
  size_t restarts() const {return restarts_;}
  size_t limited() const {return limited_;}
  double maxSolveSeconds() const {return max_solve_s_;}
  // The last plan solved (horizon_steps states, from dead_time ahead, made held() ticks
  // ago), empty after a fallback.
  const std::vector<PointState> & predicted() const {return predicted_;}

private:
  void setup(const MpcParams & mpc);
  MpcBounds bounds() const;
  // The jerk-limited reference over the horizon, from `ref` (not moved).
  std::vector<PointState> rollout(const uav_nav_core::Reference & ref, double s_stop);
  PointState nominalState(const uav_nav_core::Reference & ref) const;
  // nominalState with an acceleration the MPC can start from (see the source).
  PointState seedState(const uav_nav_core::Reference & ref) const;
  // `ref` moved dead_time ahead along the jerk-limited reference, in steps of at most
  // mpc.step; each step's reference, `ref` first and the end last.
  std::vector<uav_nav_core::Reference> ahead(
    const uav_nav_core::Reference & ref, double s_stop);
  // Starts the plan on the jerk-limited reference: the setpoints over the dead time follow it.
  void seed(const std::vector<uav_nav_core::Reference> & refs);

  // A state of the plan and the jerk applied from it (to send it again, dead_time later).
  struct Planned
  {
    double t;  // [s] on the follower's clock
    PointState x;
    Eigen::Vector3d jerk;
  };

  rclcpp::Logger logger_{rclcpp::get_logger("MpcFollower")};
  JerkLimitedFollower nominal_;  // also rolls the reference out (update() only moves the ref)
  std::unique_ptr<PointMassMpc> mpc_;
  VehicleParams vehicle_;
  double max_thrust_ratio_{0.8}, min_thrust_ratio_{0.4};
  double dead_time_{0.0};  // [s]
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  std::optional<PointState> state_;  // the plan, dead_time ahead of now
  std::deque<Planned> planned_;      // the plan over the last dead_time (the setpoints to send)
  double now_{0.0};                  // [s] the follower's clock: summed dt
  bool check_continuity_{false};
  std::vector<PointState> predicted_;
  std::vector<Eigen::Vector3d> plan_jerks_;  // the last plan's jerks, one per step
  double plan_age_{0.0};  // [s] since the last plan's first step started
  size_t solves_{0}, fallbacks_{0}, held_{0}, restarts_{0}, limited_{0};
  double max_solve_s_{0.0};
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__MPC_FOLLOWER_HPP_
