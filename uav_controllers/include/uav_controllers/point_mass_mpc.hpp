// Linear MPC on a point-mass model (triple integrator per axis, jerk as the input), built with
// CasADi and solved as a dense QP by qpOASES.
//
// Over a horizon of N steps of `step` seconds it picks the jerks that track a reference
// trajectory (position, velocity, acceleration at each step) while keeping
//   - the speed within max_speed (horizontal and vertical),
//   - the horizontal acceleration within max_horizontal_accel (the tilt limit) and the
//     vertical one within max_vertical_accel,
//   - the position within max_deviation of the reference (the collision-checked path),
//   - each jerk component within max_jerk (hard: the only bounds on the inputs).
// The state constraints are soft (one slack per group, heavily penalised), so a state
// that starts outside them still gives a solution that returns inside as fast as the jerk
// allows. Horizontal norms are polygons: speed with 16 sides (at most 2 % over the limit
// between them), acceleration and deviation with 8 (at most 8 %).
//
// The QP's Hessian and constraint matrix do not depend on the state, the reference or the
// limits, so they are built once; each solve only evaluates the linear terms.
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
  double max_tilt{0.35};         // [rad] horizontal acceleration <= g tan(max_tilt)
  double max_vertical_accel{2.0};  // [m/s^2]
  double max_jerk{4.0};          // [m/s^3] per axis
  std::string solver{"qpoases"};  // CasADi conic plugin
};

// Empty string if p is usable, otherwise what is wrong with it.
std::string validate(const MpcParams & p);

struct PointState
{
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v{Eigen::Vector3d::Zero()};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()};
};

// Exact motion under a constant jerk for dt.
PointState integrate(const PointState & x, const Eigen::Vector3d & jerk, double dt);

struct MpcBounds
{
  double max_speed{1.5};
  double max_horizontal_accel{3.6};
  double max_vertical_accel{2.0};
  double max_jerk{4.0};
  double max_deviation{0.15};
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
  // apply now and, if asked, the N predicted states; false if the solver failed.
  bool solve(
    const PointState & x0, const std::vector<PointState> & reference, const MpcBounds & bounds,
    Eigen::Vector3d & jerk, std::vector<PointState> * predicted = nullptr);

  double lastSolveSeconds() const {return last_solve_s_;}
  // Solves the solver failed and a new one, started cold, was asked.
  size_t restarts() const {return restarts_;}

private:
  struct Impl;
  MpcParams params_;
  std::unique_ptr<Impl> impl_;
  double last_solve_s_{0.0};
  size_t restarts_{0};
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__POINT_MASS_MPC_HPP_
