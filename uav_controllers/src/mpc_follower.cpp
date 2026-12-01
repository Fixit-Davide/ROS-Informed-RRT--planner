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

MpcFollower::MpcFollower(const FollowerParams & follower, const MpcParams & mpc)
: nominal_(follower), mpc_(std::make_unique<PointMassMpc>(mpc))
{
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
  p.max_tilt = declareOrGet(
    *node, m + "max_tilt", p.max_tilt, "[rad] horizontal acceleration <= g tan(max_tilt)");
  p.max_vertical_accel = declareOrGet(
    *node, m + "max_vertical_accel", p.max_vertical_accel, "[m/s^2]");
  p.max_jerk = declareOrGet(*node, m + "max_jerk", p.max_jerk, "[m/s^3] per axis");
  const auto err = validate(p);
  if (!err.empty()) {throw std::invalid_argument(name + ".mpc: " + err);}
  mpc_ = std::make_unique<PointMassMpc>(p);
  solves_ = fallbacks_ = restarts_ = 0;
  max_solve_s_ = 0.0;
  RCLCPP_INFO(
    logger_, "MPC follower: %d steps of %.2f s, within %.2f m of the reference, tilt %.2f rad, "
    "jerk %.1f m/s^3", p.horizon_steps, p.step, p.max_deviation, p.max_tilt, p.max_jerk);
}

void MpcFollower::cleanup()
{
  nominal_.cleanup();
  path_.reset();
  state_.reset();
  predicted_.clear();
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
  b.max_horizontal_accel = kGravity * std::tan(p.max_tilt);
  b.max_vertical_accel = p.max_vertical_accel;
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
  return x;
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
  // Start from the jerk-limited reference when there is no plan to continue: the first path,
  // a long pause, or a new path that does not continue the old motion.
  const PointState here = nominalState(ref);
  if (state_ && (check_continuity_ || dt > 0.5)) {
    const bool near = (state_->p - here.p).norm() <= 1.5 * b.max_deviation &&
      (state_->v - here.v).norm() <= 0.5 && dt <= 0.5;
    if (!near) {state_.reset();}
  }
  check_continuity_ = false;
  if (!state_) {state_ = here;}

  const auto reference = rollout(ref, s_stop);
  const auto sp_nominal = nominal_.update(ref, s_stop, vehicle_position, dt);

  Eigen::Vector3d jerk;
  ++solves_;
  const bool ok = mpc_->solve(*state_, reference, b, jerk, &predicted_);
  max_solve_s_ = std::max(max_solve_s_, mpc_->lastSolveSeconds());
  if (mpc_->restarts() != restarts_) {
    restarts_ = mpc_->restarts();
    RCLCPP_WARN(
      logger_, "MPC solver failed and was restarted cold (%zu times in %zu solves), %.1f ms",
      restarts_, solves_, mpc_->lastSolveSeconds() * 1e3);
  }
  if (!ok) {
    ++fallbacks_;
    predicted_.clear();
    state_ = PointState{sp_nominal.position, sp_nominal.velocity, sp_nominal.acceleration};
    RCLCPP_WARN(logger_, "MPC failed (%zu of %zu solves): jerk-limited setpoint", fallbacks_,
      solves_);
    return sp_nominal;
  }
  state_ = integrate(*state_, jerk, dt);
  uav_nav_core::Setpoint sp;
  sp.position = state_->p;
  sp.velocity = state_->v;
  sp.acceleration = state_->a;
  sp.yaw = sp_nominal.yaw;
  return sp;
}

}  // namespace uav_controllers

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(uav_controllers::MpcFollower, uav_nav_core::PathFollower)
