#include "uav_controllers/jerk_limited_follower.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

namespace uav_controllers
{

namespace
{

double wrapPi(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double declareOrGet(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & name, double def,
  const std::string & description)
{
  if (!node.has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description + " (can be changed at runtime)";
    node.declare_parameter<double>(name, def, d);
  }
  return node.get_parameter(name).as_double();
}

}  // namespace

std::string validate(const FollowerParams & p)
{
  const auto & l = p.limits;
  if (!(l.max_speed > 0.0) || !(l.max_accel > 0.0) || !(l.max_lateral_accel > 0.0) ||
    !(l.max_jerk > 0.0) || !(p.max_yaw_rate > 0.0))
  {
    return "max_speed, max_accel, max_lateral_accel, max_jerk and max_yaw_rate must be > 0";
  }
  if (!(l.corner_deviation >= 0.0)) {return "corner_deviation must be >= 0";}
  if (!(p.lag_soft >= 0.0) || !(p.lag_max > p.lag_soft)) {
    return "tracking_lag_max must be > tracking_lag_soft >= 0";
  }
  if (!(p.heading_tolerance >= 0.0) || !(p.heading_tolerance < M_PI / 2.0) ||
    !(p.yaw_lookahead >= 0.0))
  {
    return "heading_tolerance must be in [0, pi/2), yaw_lookahead >= 0";
  }
  if (!(p.px4_position_gain >= 0.0)) {return "px4_position_gain must be >= 0";}
  return {};
}

double headingSpeedScale(double error, double tolerance)
{
  if (!(tolerance > 0.0)) {return 1.0;}
  return std::clamp(2.0 - std::abs(error) / tolerance, 0.0, 1.0);
}

JerkLimitedFollower::JerkLimitedFollower(const FollowerParams & params)
: params_(params)
{
  const auto err = validate(params_);
  if (!err.empty()) {throw std::invalid_argument(err);}
}

void JerkLimitedFollower::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name)
{
  auto node = parent.lock();
  if (!node) {throw std::runtime_error("JerkLimitedFollower: the parent node is gone");}
  name_ = name;
  logger_ = node->get_logger().get_child(name);
  auto & l = params_.limits;
  l.max_speed = declareOrGet(*node, name + ".max_speed", 1.5, "[m/s]");
  l.max_accel = declareOrGet(
    *node, name + ".max_accel", 1.0, "[m/s^2] along the path (braking uses up to 2x)");
  l.max_lateral_accel = declareOrGet(
    *node, name + ".max_lateral_accel", 1.0, "[m/s^2] sets the corner speeds");
  l.max_jerk = declareOrGet(*node, name + ".max_jerk", 2.0, "[m/s^3]");
  l.corner_deviation = declareOrGet(
    *node, name + ".corner_deviation", 0.15,
    "[m] corners are flown slowly enough to stay within this of the corner point; 0: off");
  params_.max_yaw_rate = declareOrGet(
    *node, name + ".max_yaw_rate", 1.0, "[rad/s] yaw follows the path direction");
  params_.heading_tolerance = declareOrGet(
    *node, name + ".heading_tolerance", 0.35,
    "[rad] full speed with the yaw within this of the path direction, a stop at twice it "
    "(turns toward the path before moving); 0: off");
  params_.yaw_lookahead = declareOrGet(
    *node, name + ".yaw_lookahead", 0.5, "[s] the yaw aims at the path direction this far ahead");
  params_.lag_soft = declareOrGet(
    *node, name + ".tracking_lag_soft", 1.0,
    "[m] the reference slows down above this distance from the vehicle");
  params_.lag_max = declareOrGet(
    *node, name + ".tracking_lag_max", 2.0, "[m] ... and waits for the vehicle at this distance");
  params_.px4_position_gain = declareOrGet(
    *node, name + ".px4_position_gain", 0.0,
    "PX4's MPC_XY_P (0.95): the velocity sent is lowered so that PX4's catch-up stays within "
    "max_speed; 0: off");
  const auto err = validate(params_);
  if (!err.empty()) {throw std::invalid_argument(name + ": " + err);}

  on_set_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {return validateChange(p);});
  post_set_handle_ = node->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {applyChange(p);});
  RCLCPP_INFO(
    logger_, "Jerk-limited follower: %.2f m/s, %.2f m/s^2 (lateral %.2f), %.2f m/s^3, corners "
    "within %.2f m, PX4 position gain %.2f", l.max_speed, l.max_accel, l.max_lateral_accel,
    l.max_jerk, l.corner_deviation, params_.px4_position_gain);
}

void JerkLimitedFollower::cleanup()
{
  on_set_handle_.reset();
  post_set_handle_.reset();
  path_.reset();
  profile_ = SpeedProfile();
}

bool JerkLimitedFollower::assign(
  const std::vector<rclcpp::Parameter> & changed, FollowerParams & p) const
{
  bool any = false;
  for (const auto & param : changed) {
    const std::string & n = param.get_name();
    if (n.rfind(name_ + ".", 0) != 0) {continue;}
    const std::string key = n.substr(name_.size() + 1);
    double * target =
      key == "max_speed" ? &p.limits.max_speed :
      key == "max_accel" ? &p.limits.max_accel :
      key == "max_lateral_accel" ? &p.limits.max_lateral_accel :
      key == "max_jerk" ? &p.limits.max_jerk :
      key == "corner_deviation" ? &p.limits.corner_deviation :
      key == "max_yaw_rate" ? &p.max_yaw_rate :
      key == "heading_tolerance" ? &p.heading_tolerance :
      key == "yaw_lookahead" ? &p.yaw_lookahead :
      key == "tracking_lag_soft" ? &p.lag_soft :
      key == "tracking_lag_max" ? &p.lag_max :
      key == "px4_position_gain" ? &p.px4_position_gain : nullptr;
    if (!target) {continue;}
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      throw std::invalid_argument(n + " must be a double");
    }
    *target = param.as_double();
    any = true;
  }
  return any;
}

rcl_interfaces::msg::SetParametersResult JerkLimitedFollower::validateChange(
  const std::vector<rclcpp::Parameter> & changed) const
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  FollowerParams p = params_;
  try {
    if (!assign(changed, p)) {return res;}
  } catch (const std::invalid_argument & e) {
    res.successful = false;
    res.reason = e.what();
    return res;
  }
  res.reason = validate(p);
  res.successful = res.reason.empty();
  return res;
}

void JerkLimitedFollower::applyChange(const std::vector<rclcpp::Parameter> & changed)
{
  FollowerParams p = params_;
  try {
    if (!assign(changed, p)) {return;}
  } catch (const std::invalid_argument &) {
    return;  // rejected by validateChange
  }
  params_ = p;
  if (path_) {profile_ = SpeedProfile(path_, params_.limits, caps_);}
  const auto & l = params_.limits;
  RCLCPP_INFO(
    logger_, "Limits changed: %.2f m/s, %.2f m/s^2 (lateral %.2f), %.2f m/s^3, yaw %.2f rad/s, "
    "lag %.2f / %.2f m", l.max_speed, l.max_accel, l.max_lateral_accel, l.max_jerk,
    params_.max_yaw_rate, params_.lag_soft, params_.lag_max);
}

void JerkLimitedFollower::setPath(const std::shared_ptr<const uav_nav_core::ArcLengthPath> & path)
{
  path_ = path;
  caps_.clear();
  profile_ = SpeedProfile(path_, params_.limits);
}

void JerkLimitedFollower::setSpeedCaps(const std::vector<double> & caps)
{
  caps_ = caps;
  if (path_) {profile_ = SpeedProfile(path_, params_.limits, caps_);}
}

double JerkLimitedFollower::stoppingDistance(const uav_nav_core::Reference & ref) const
{
  return ref.v * ref.v / (2.0 * params_.limits.max_accel);
}

// The reference speed follows the speed profile with bounded, jerk-limited acceleration.
uav_nav_core::Setpoint JerkLimitedFollower::update(
  uav_nav_core::Reference & ref, double s_stop, const Eigen::Vector3d & vehicle_position, double dt)
{
  uav_nav_core::Setpoint sp;
  if (!path_ || path_->empty()) {
    sp.position = vehicle_position;
    sp.yaw = ref.yaw;
    ref.v = ref.a = 0.0;
    return sp;
  }
  const auto & l = params_.limits;
  const double a = l.max_accel;
  const double j = l.max_jerk;
  const double s_end = std::clamp(s_stop, ref.s, path_->length());

  // Speed limit here and where the reference will be once a jerk-limited deceleration has
  // ramped in (a / max_jerk seconds), so braking starts early enough to be smooth.
  const double s_ahead = ref.s + ref.v * a / j;
  double v_cap = std::min(profile_.speedLimit(ref.s), profile_.speedLimit(s_ahead));
  if (s_end < path_->length() - 1e-9) {
    // Stop point before the end of the path (braking before a block, a cancel).
    const double d = std::max(0.0, s_end - std::max(ref.s, std::min(s_ahead, s_end)));
    v_cap = std::min(v_cap, std::sqrt(2.0 * a * d));
  }
  // Do not run away from a vehicle that cannot keep up.
  const double lag = (path_->position(ref.s) - vehicle_position).norm();
  if (lag > params_.lag_soft) {
    v_cap *= std::clamp(
      (params_.lag_max - lag) / (params_.lag_max - params_.lag_soft), 0.0, 1.0);
  }

  // Face the way the vehicle goes: the yaw aims at the path direction yaw_lookahead ahead
  // (it turns into a corner before it), and the speed waits for it. A path that starts off
  // the nose is turned toward on the spot. Vertical stretches leave the yaw as it is.
  const double s_look = std::min(ref.s + ref.v * params_.yaw_lookahead, path_->length());
  const Eigen::Vector3d t_look = path_->tangent(s_look);
  const bool steer = t_look.head<2>().norm() > 0.3;
  const double yaw_target = steer ? std::atan2(t_look.y(), t_look.x()) : ref.yaw;
  const double heading_scale =
    headingSpeedScale(wrapPi(yaw_target - ref.yaw), params_.heading_tolerance);
  // Slowing for the heading goes through the jerk limit (it is a target, not a cap).
  const double v_target = v_cap * heading_scale;

  // Jerk-limited speed control: the acceleration needed to reach v_cap within one control
  // period (at least 0.1 s) is clamped to [-2a, a] and may change by at most max_jerk * dt
  // per tick. The braking profile uses a, so the jerk-limited ramp up to 2a has room to
  // follow it; if it falls behind, the clamp below holds the speed at v_cap.
  double a_des = dt > 0.0 ? (v_target - ref.v) / std::max(dt, 0.1) : 0.0;
  a_des = std::clamp(a_des, -2.0 * a, a);
  // Taper the acceleration so it reaches zero as the speed reaches the target (v + a^2 / 2j).
  if (a_des > 0.0) {
    a_des = std::min(a_des, std::sqrt(2.0 * j * std::max(0.0, v_target - ref.v)));
  }
  ref.a = std::clamp(a_des, ref.a - j * dt, ref.a + j * dt);
  // Never exceed the speed limit, even if the jerk limit is still ramping the braking up.
  const double v_prev = ref.v;
  ref.v = std::clamp(ref.v + ref.a * dt, 0.0, std::max(v_cap, 0.0));
  if (dt > 0.0) {ref.a = (ref.v - v_prev) / dt;}
  // The braking profile tends to zero at the stop point: creep the last centimetres.
  if (ref.v < 0.05 && ref.s < s_end - 1e-3 && lag < params_.lag_soft && heading_scale > 0.0) {
    ref.v = 0.05;
    ref.a = 0.0;  // the creep is a constant speed: no acceleration feed-forward
  }
  ref.s = std::min(ref.s + ref.v * dt, s_end);
  const bool stopped = ref.s >= s_end - 1e-6;
  if (stopped) {
    ref.v = std::min(ref.v, v_cap);
    ref.a = 0.0;
  }

  if (steer) {
    const double step = params_.max_yaw_rate * dt;
    ref.yaw = wrapPi(ref.yaw + std::clamp(wrapPi(yaw_target - ref.yaw), -step, step));
  }
  sp.yaw = ref.yaw;
  if (stopped) {
    sp.position = path_->position(ref.s);
    return sp;
  }
  const Eigen::Vector3d t = path_->tangent(ref.s);
  sp.position = path_->position(ref.s);
  // PX4 flies at the velocity sent plus its position gain times the distance to the position
  // sent: one that fell behind (it lags while it tilts into an acceleration) would catch up
  // above max_speed. Along the path, keep that sum within max_speed; across it, PX4 still
  // pulls the vehicle back onto the path.
  double v_sent = ref.v;
  if (params_.px4_position_gain > 0.0) {
    const double behind = (sp.position - vehicle_position).dot(t);
    v_sent = std::clamp(l.max_speed - params_.px4_position_gain * behind, 0.0, ref.v);
  }
  sp.velocity = v_sent * t;
  sp.acceleration = ref.a * t;
  return sp;
}

}  // namespace uav_controllers

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(uav_controllers::JerkLimitedFollower, uav_nav_core::PathFollower)
