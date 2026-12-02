#include "uav_controllers/mpc_follower.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace uav_controllers
{

namespace
{

constexpr double kGravity = 9.81;
// [s] a failed solve goes on with the last plan for at most this long: long enough for a
// solve stopped at max_iterations to finish on the next ticks, short enough that a plan made
// before a stop point jumped close is not flown for long.
constexpr double kMaxHold = 0.3;

// Thrust to hover over the most thrust.
double hoverRatio(const VehicleParams & v)
{
  return v.mass * kGravity / v.maxThrust();
}

template<typename T>
T declareOrGet(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & name, T def,
  const std::string & description)
{
  if (!node.has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description + " (read at configure)";
    d.read_only = true;
    node.declare_parameter<T>(name, def, d);
  }
  return node.get_parameter(name).get_value<T>();
}

}  // namespace

double VehicleParams::maxThrust() const
{
  return rotors * motor_constant * max_rotor_speed * max_rotor_speed;
}

double VehicleParams::hoverRotorSpeed() const
{
  return std::sqrt(mass * kGravity / (rotors * motor_constant));
}

double VehicleParams::drag() const
{
  return rotors * rotor_drag_coefficient * hoverRotorSpeed() / mass;
}

std::string validate(const VehicleParams & v)
{
  if (!(v.mass > 0.0) || v.rotors < 1 || !(v.motor_constant > 0.0) || !(v.max_rotor_speed > 0.0) ||
    !(v.rotor_drag_coefficient >= 0.0))
  {
    return "mass, rotors, motor_constant and max_rotor_speed must be > 0, "
           "rotor_drag_coefficient >= 0";
  }
  return {};
}

MpcFollower::MpcFollower(
  const FollowerParams & follower, const MpcParams & mpc, const VehicleParams & vehicle,
  double max_thrust_ratio, double min_thrust_ratio, double dead_time)
: nominal_(follower), vehicle_(vehicle), max_thrust_ratio_(max_thrust_ratio),
  min_thrust_ratio_(min_thrust_ratio), dead_time_(dead_time)
{
  setup(mpc);
}

void MpcFollower::setup(const MpcParams & mpc)
{
  auto err = validate(vehicle_);
  if (err.empty()) {
    const double hover = hoverRatio(vehicle_);
    if (!(max_thrust_ratio_ <= 1.0) || !(min_thrust_ratio_ >= 0.0) ||
      !(max_thrust_ratio_ > 1.05 * hover) || !(min_thrust_ratio_ < 0.95 * hover))
    {
      err = "the thrust range [min_thrust_ratio, max_thrust_ratio] must be within [0, 1] and "
        "around hover (" + std::to_string(hover) + " of the most thrust) by 5 %";
    }
  }
  if (err.empty() && !(dead_time_ >= 0.0 && dead_time_ <= 1.0)) {
    err = "dead_time must be in [0, 1] s";
  }
  if (!err.empty()) {throw std::invalid_argument(err);}
  MpcParams p = mpc;
  p.drag = vehicle_.drag();
  mpc_ = std::make_unique<PointMassMpc>(p);
  solves_ = fallbacks_ = held_ = restarts_ = limited_ = 0;
  max_solve_s_ = 0.0;
}

void MpcFollower::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name)
{
  nominal_.configure(parent, name);
  auto node = parent.lock();
  if (!node) {throw std::runtime_error("MpcFollower: the parent node is gone");}
  logger_ = node->get_logger().get_child(name);
  const std::string m = name + ".mpc.";
  MpcParams p;
  p.horizon_steps = static_cast<int>(declareOrGet<int64_t>(
      *node, m + "horizon_steps", p.horizon_steps, "steps planned ahead"));
  p.step = declareOrGet(*node, m + "step", p.step, "[s] length of a step");
  p.weight_position = declareOrGet(
    *node, m + "weight_position", p.weight_position, "tracking weight of the position");
  p.weight_velocity = declareOrGet(
    *node, m + "weight_velocity", p.weight_velocity, "tracking weight of the velocity");
  p.weight_accel = declareOrGet(
    *node, m + "weight_accel", p.weight_accel, "tracking weight of the acceleration");
  p.weight_jerk = declareOrGet(*node, m + "weight_jerk", p.weight_jerk, "weight of the jerk");
  p.terminal_weight = declareOrGet(
    *node, m + "terminal_weight", p.terminal_weight, "last step's tracking weights times this");
  p.max_deviation = declareOrGet(
    *node, m + "max_deviation", p.max_deviation, "[m] from the jerk-limited reference");
  p.max_tilt = declareOrGet(*node, m + "max_tilt", p.max_tilt, "[rad] of the thrust from vertical");
  p.max_jerk = declareOrGet(*node, m + "max_jerk", p.max_jerk, "[m/s^3] per axis");
  p.max_iterations = static_cast<int>(declareOrGet<int64_t>(
      *node, m + "max_iterations", p.max_iterations,
      "working-set changes per solve at most (qpOASES, ~0.2 ms each); 0: the solver's own"));
  p.accel_lag = declareOrGet(
    *node, m + "accel_lag", p.accel_lag,
    "[s] time constant of the vehicle reaching the acceleration sent; 0: none");
  dead_time_ = declareOrGet(
    *node, m + "dead_time", dead_time_,
    "[s] before the vehicle starts reaching the acceleration sent; 0: none");
  max_thrust_ratio_ = declareOrGet(
    *node, m + "max_thrust_ratio", max_thrust_ratio_, "most of the vehicle's thrust used");
  min_thrust_ratio_ = declareOrGet(
    *node, m + "min_thrust_ratio", min_thrust_ratio_, "least of the vehicle's thrust used");
  const std::string v = name + ".vehicle.";
  vehicle_.mass = declareOrGet(*node, v + "mass", vehicle_.mass, "[kg]");
  vehicle_.rotors = static_cast<int>(declareOrGet<int64_t>(
      *node, v + "rotors", vehicle_.rotors, "number of rotors"));
  vehicle_.motor_constant = declareOrGet(
    *node, v + "motor_constant", vehicle_.motor_constant,
    "[N s^2] rotor thrust = motor_constant * omega^2");
  vehicle_.max_rotor_speed = declareOrGet(
    *node, v + "max_rotor_speed", vehicle_.max_rotor_speed, "[rad/s]");
  vehicle_.rotor_drag_coefficient = declareOrGet(
    *node, v + "rotor_drag_coefficient", vehicle_.rotor_drag_coefficient,
    "rotor drag = rotor_drag_coefficient * omega * horizontal speed [N]");
  const auto err = validate(p);
  if (!err.empty()) {throw std::invalid_argument(name + ".mpc: " + err);}
  try {
    setup(p);
  } catch (const std::invalid_argument & e) {
    throw std::invalid_argument(name + ": " + e.what());
  }
  RCLCPP_INFO(
    logger_, "MPC follower: %d steps of %.2f s, within %.2f m of the reference, tilt %.2f rad, "
    "jerk %.1f m/s^3, thrust %.2f-%.2f of %.1f N (hover %.2f), drag %.3f 1/s, "
    "dead time %.3f s, lag %.3f s, %d iterations at most",
    p.horizon_steps, p.step, p.max_deviation, p.max_tilt, p.max_jerk, min_thrust_ratio_,
    max_thrust_ratio_, vehicle_.maxThrust(), hoverRatio(vehicle_), vehicle_.drag(), dead_time_,
    p.accel_lag, p.max_iterations);
}

void MpcFollower::cleanup()
{
  nominal_.cleanup();
  path_.reset();
  state_.reset();
  planned_.clear();
  predicted_.clear();
  plan_jerks_.clear();
}

void MpcFollower::setPath(const std::shared_ptr<const uav_nav_core::ArcLengthPath> & path)
{
  nominal_.setPath(path);
  path_ = path;
  // A spliced path continues from where the reference is: keep the planned motion if it is
  // still near it (checked on the next update, which has the reference).
  check_continuity_ = true;
}

double MpcFollower::stoppingDistance(const uav_nav_core::Reference & ref) const
{
  return nominal_.stoppingDistance(ref);
}

MpcBounds MpcFollower::bounds() const
{
  const auto & p = mpc_->params();
  MpcBounds b;
  b.max_speed = nominal_.params().limits.max_speed;
  const double most = vehicle_.maxThrust() / vehicle_.mass;
  b.max_thrust_accel = max_thrust_ratio_ * most;
  b.min_thrust_accel = min_thrust_ratio_ * most;
  b.max_jerk = p.max_jerk;
  b.max_deviation = p.max_deviation;
  return b;
}

PointState MpcFollower::nominalState(const uav_nav_core::Reference & ref) const
{
  PointState x;
  x.p = path_->position(ref.s);
  const Eigen::Vector3d t = path_->tangent(ref.s);
  x.v = ref.v * t;
  x.a = ref.a * t;
  x.c = x.a;
  return x;
}

std::vector<uav_nav_core::Reference> MpcFollower::ahead(
  const uav_nav_core::Reference & ref, double s_stop)
{
  std::vector<uav_nav_core::Reference> out{ref};
  const int n = static_cast<int>(std::ceil(dead_time_ / mpc_->params().step - 1e-9));
  for (int i = 0; i < n; ++i) {
    uav_nav_core::Reference r = out.back();
    nominal_.update(r, s_stop, path_->position(r.s), dead_time_ / n);
    out.push_back(r);
  }
  return out;
}

PointState MpcFollower::seedState(const uav_nav_core::Reference & ref) const
{
  // The reference's acceleration, within what the MPC can take back: the jerk-limited
  // reference may stop within a tick (a stop point that jumps close: its acceleration is
  // then the speed lost over dt), the MPC only at max_jerk. A plan started with such an
  // acceleration would keep it for |c| / max_jerk seconds and fly backwards. Along the path
  // it is kept within the reference's own range [-2 max_accel, max_accel], and braking
  // within sqrt(2 max_jerk v): what can be ramped out before the speed reaches zero.
  PointState x = nominalState(ref);
  const double a = nominal_.params().limits.max_accel;
  double along = std::clamp(ref.a, -2.0 * a, a);
  if (along < 0.0) {
    along = std::max(along, -std::sqrt(2.0 * mpc_->params().max_jerk * std::max(ref.v, 0.0)));
  }
  x.a = x.c = along * path_->tangent(ref.s);
  return x;
}

void MpcFollower::seed(const std::vector<uav_nav_core::Reference> & refs)
{
  planned_.clear();
  const double h = refs.size() > 1 ? dead_time_ / static_cast<double>(refs.size() - 1) : 0.0;
  PointState x = seedState(refs.front());
  for (size_t i = 1; i < refs.size(); ++i) {
    const PointState next = seedState(refs[i]);
    planned_.push_back({now_ + (i - 1) * h, x, (next.c - x.c) / h});
    x = next;
  }
  state_ = x;
}

std::vector<PointState> MpcFollower::rollout(const uav_nav_core::Reference & ref, double s_stop)
{
  const auto & p = mpc_->params();
  std::vector<PointState> out;
  out.reserve(p.horizon_steps);
  uav_nav_core::Reference r = ref;
  for (int k = 0; k < p.horizon_steps; ++k) {
    // As if the vehicle were on the reference: the lag guard only acts on the real tick.
    const auto sp = nominal_.update(r, s_stop, path_->position(r.s), p.step);
    out.push_back({sp.position, sp.velocity, sp.acceleration});
  }
  return out;
}

uav_nav_core::Setpoint MpcFollower::update(
  uav_nav_core::Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position, double dt)
{
  if (!path_ || path_->empty() || !mpc_) {
    state_.reset();
    return nominal_.update(ref, s_stop, vehicle_position, dt);
  }
  const MpcBounds b = bounds();
  const auto refs = ahead(ref, s_stop);
  // Start from the jerk-limited reference when there is no plan to continue: the first path,
  // a long pause, or a new path that does not continue the old motion.
  const PointState there = nominalState(refs.back());
  if (state_ && (check_continuity_ || dt > 0.5)) {
    const bool near = (state_->p - there.p).norm() <= 1.5 * b.max_deviation &&
      (state_->v - there.v).norm() <= 0.5 && dt <= 0.5;
    if (!near) {state_.reset();}
  }
  check_continuity_ = false;
  if (!state_) {
    seed(refs);
    plan_jerks_.clear();  // a plan from another start
  }

  const auto reference = rollout(refs.back(), s_stop);
  const auto sp_nominal = nominal_.update(ref, s_stop, vehicle_position, dt);

  Eigen::Vector3d jerk;
  ++solves_;
  const PointState from_state = *state_;
  const bool ok = mpc_->solve(*state_, reference, b, jerk, &predicted_);
  max_solve_s_ = std::max(max_solve_s_, mpc_->lastSolveSeconds());
  if (mpc_->restarts() != restarts_) {
    restarts_ = mpc_->restarts();
    RCLCPP_WARN(
      logger_, "MPC solver failed and was restarted cold (%zu times in %zu solves), %.1f ms",
      restarts_, solves_, mpc_->lastSolveSeconds() * 1e3);
  }
  if (mpc_->limited() != limited_) {
    limited_ = mpc_->limited();
    RCLCPP_WARN(
      logger_, "MPC solve stopped at %d iterations (%zu times in %zu solves), %.1f ms",
      mpc_->params().max_iterations, limited_, solves_, mpc_->lastSolveSeconds() * 1e3);
  }
  const double step = mpc_->params().step;
  if (ok) {
    // The plan's jerks, to go on with if a later solve fails.
    plan_jerks_.clear();
    PointState prev = from_state;
    for (const auto & x : predicted_) {
      plan_jerks_.push_back((x.c - prev.c) / step);
      prev = x;
    }
    plan_age_ = 0.0;
  } else {
    // Go on with the last plan: its jerk at this time (constant over each of its steps).
    const auto k = static_cast<size_t>(std::floor(plan_age_ / step + 1e-9));
    if (plan_age_ + dt <= kMaxHold + 1e-9 && k < plan_jerks_.size()) {
      jerk = plan_jerks_[k];
      ++held_;
    } else {
      ++fallbacks_;
      predicted_.clear();
      plan_jerks_.clear();
      // The next tick starts again from the jerk-limited reference (this setpoint).
      state_.reset();
      planned_.clear();
      now_ += dt;
      RCLCPP_WARN(logger_, "MPC failed (%zu of %zu solves): jerk-limited setpoint", fallbacks_,
        solves_);
      return sp_nominal;
    }
  }
  plan_age_ += dt;
  const double lag = mpc_->params().accel_lag;
  planned_.push_back({now_ + dead_time_, *state_, jerk});
  state_ = integrate(*state_, jerk, dt, lag);
  now_ += dt;
  // The plan as it was dead_time ago gives where the vehicle will be now (at the end of this
  // tick); the acceleration to command now is the plan's newest, with the rotor drag at its
  // speed: PX4 turns that into thrust, and the vehicle reaches it dead_time later (ahead of
  // it also by the lag).
  while (planned_.size() > 1 && planned_[1].t <= now_ + 1e-9) {planned_.pop_front();}
  const Planned & from = planned_.front();
  const PointState now = integrate(from.x, from.jerk, std::max(0.0, now_ - from.t), lag);
  uav_nav_core::Setpoint sp;
  sp.position = now.p;
  sp.velocity = now.v;
  sp.acceleration = state_->c;
  sp.acceleration.head<2>() += mpc_->params().drag * state_->v.head<2>();
  sp.yaw = sp_nominal.yaw;
  return sp;
}

}  // namespace uav_controllers

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(uav_controllers::MpcFollower, uav_nav_core::PathFollower)
