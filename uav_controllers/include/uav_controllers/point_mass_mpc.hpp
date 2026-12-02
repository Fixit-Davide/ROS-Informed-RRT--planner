// Linear MPC on a point-mass model (triple integrator per axis, jerk as the input), built with
// CasADi and solved as a dense QP by qpOASES.
//
// The model: the jerk drives the acceleration commanded, c; the vehicle's acceleration a
// follows c with a first-order lag of time constant `accel_lag` (PX4 turning the vehicle to
// the new thrust direction); a integrates into velocity and position. With accel_lag = 0,
// a = c (a plain triple integrator).
//
// The thrust the vehicle needs, per unit mass, is f = c + drag * v_horizontal + g e_z (rotor
// drag grows with the horizontal speed). Over a horizon of N steps of `step` seconds the MPC
// picks the jerks that track a reference trajectory (position, velocity, acceleration at each
// step) while keeping
//   - the speed within max_speed (horizontal and vertical),
//   - the tilt within max_tilt: |f_horizontal| <= tan(max_tilt) f_z,
//   - |f| within max_thrust_accel and f_z above min_thrust_accel (the motors' range),
//   - the position within max_deviation of the reference (the collision-checked path),
//   - each jerk component within max_jerk (hard: the only bounds on the inputs).
// All of these are linear in the jerks, so the problem stays a QP. The state constraints are
// soft (one slack per group, heavily penalised), so a state that starts outside them still
// gives a solution that returns inside as fast as the jerk allows. Norms are polygons: the
// horizontal speed with 16 sides (at most 2 % over the limit between them), the tilt cone
// and the deviation with 8 (at most 8 %), the thrust ball with 17 planes over the tilt cone
// (a few %).
//
// The QP's Hessian and constraint matrix do not depend on the state, the reference or the
// bounds, so they are built once; each solve only evaluates the linear terms.
#ifndef UAV_CONTROLLERS__POINT_MASS_MPC_HPP_
#define UAV_CONTROLLERS__POINT_MASS_MPC_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace casadi
{
class Function;
}

namespace uav_controllers
{

struct MpcParams
{
  int horizon_steps{20};
  double step{0.1};              // [s]
  double weight_position{20.0};
  double weight_velocity{2.0};
  double weight_accel{0.2};
  double weight_jerk{0.02};
  double terminal_weight{5.0};   // the last step's tracking weights times this
  double max_deviation{0.15};    // [m] from the reference position (the planning margin)
  double max_tilt{0.35};         // [rad] of the thrust from vertical
  double max_jerk{4.0};          // [m/s^3] per axis
  double accel_lag{0.0};         // [s] time constant of a following c; 0: none
  double drag{0.0};              // [1/s] horizontal drag acceleration per m/s of speed
  std::string solver{"qpoases"};  // CasADi conic plugin
  // qpOASES only: working-set changes per solve, at most (each takes ~0.2 ms here); a solve
  // that needs more stops and fails as limited(). 0: qpOASES's own (5 x (variables +
  // constraints), seconds). Its CPU-time limit is not used: CasADi's qpOASES is built
  // without a clock (it always reads -1 s).
  int max_iterations{0};
};

// Empty string if p is usable, otherwise what is wrong with it.
std::string validate(const MpcParams & p);

// A reference state only uses p, v and a.
struct PointState
{
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v{Eigen::Vector3d::Zero()};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()};  // the vehicle's acceleration
  Eigen::Vector3d c{Eigen::Vector3d::Zero()};  // the acceleration commanded
};

// Exact motion under a constant jerk for dt, a following c with time constant `lag` (0: a
// equals c at the end of dt).
PointState integrate(
  const PointState & x, const Eigen::Vector3d & jerk, double dt, double lag = 0.0);

struct MpcBounds
{
  double max_speed{1.5};           // [m/s]
  double max_thrust_accel{12.5};   // [m/s^2] thrust / mass, at most
  double min_thrust_accel{6.3};    // [m/s^2] thrust / mass, at least
  double max_jerk{4.0};            // [m/s^3]
  double max_deviation{0.15};      // [m]
};

class PointMassMpc
{
public:
  // Throws std::invalid_argument for unusable parameters.
  explicit PointMassMpc(const MpcParams & params);
  ~PointMassMpc();
  PointMassMpc(const PointMassMpc &) = delete;
  PointMassMpc & operator=(const PointMassMpc &) = delete;

  const MpcParams & params() const {return params_;}

  // `reference` holds the N states at step * (1..N) from now. On success fills the jerk to
  // apply now and, if asked, the N predicted states; false if the solver failed or stopped
  // at max_iterations (it then goes on from where it stopped on the next solve).
  bool solve(
    const PointState & x0, const std::vector<PointState> & reference, const MpcBounds & bounds,
    Eigen::Vector3d & jerk, std::vector<PointState> * predicted = nullptr);

  double lastSolveSeconds() const {return last_solve_s_;}
  // Solves the solver failed and a new one, started cold, was asked.
  size_t restarts() const {return restarts_;}
  // Solves stopped at max_iterations.
  size_t limited() const {return limited_;}

private:
  struct Impl;
  MpcParams params_;
  std::unique_ptr<Impl> impl_;
  double last_solve_s_{0.0};
  size_t restarts_{0};
  size_t limited_{0};
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__POINT_MASS_MPC_HPP_
