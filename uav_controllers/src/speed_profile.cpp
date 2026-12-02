#include "uav_controllers/speed_profile.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace uav_controllers
{

SpeedProfile::SpeedProfile(
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path, const Limits & limits,
  const std::vector<double> & vertex_caps)
: path_(std::move(path)), limits_(limits)
{
  if (!(limits.max_speed > 0.0) || !(limits.max_accel > 0.0) || !(limits.max_lateral_accel > 0.0)) {
    throw std::invalid_argument("speed profile limits must be positive");
  }
  if (!(limits.corner_deviation >= 0.0)) {
    throw std::invalid_argument("corner_deviation must be >= 0");
  }
  if (empty()) {return;}
  const auto & pts = path_->points();
  const std::size_t n = pts.size();

  // Corner speeds: v = sqrt(a_lat / kappa), kappa ~ turn angle / mean adjacent segment length.
  vmax_.assign(n, limits.max_speed);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const Eigen::Vector3d d0 = pts[i] - pts[i - 1];
    const Eigen::Vector3d d1 = pts[i + 1] - pts[i];
    const double c = std::clamp(d0.normalized().dot(d1.normalized()), -1.0, 1.0);
    const double angle = std::acos(c);
    if (angle < 1e-6) {continue;}
    const double kappa = angle / (0.5 * (d0.norm() + d1.norm()));
    vmax_[i] = std::min(limits.max_speed, std::sqrt(limits.max_lateral_accel / kappa));
    if (limits.corner_deviation > 0.0) {
      // The turn across a window around the vertex: a corner the planner cut into several
      // small bends close together is one corner for the vehicle.
      const double s_i = path_->vertexArcLength(i);
      const Eigen::Vector3d t_in = path_->tangent(std::max(0.0, s_i - kCornerWindow));
      const Eigen::Vector3d t_out = path_->tangent(std::min(path_->length(), s_i + kCornerWindow));
      const double turn = std::acos(std::clamp(t_in.dot(t_out), -1.0, 1.0));
      const double k = 1.0 / std::cos(0.5 * std::max(turn, angle)) - 1.0;  // inf at a U-turn
      if (k > 0.0) {
        vmax_[i] = std::min(vmax_[i], std::sqrt(limits.max_lateral_accel * limits.corner_deviation / k));
      }
    }
  }
  if (vertex_caps.size() == n) {
    caps_.assign(n, limits.max_speed);
    for (std::size_t i = 0; i < n; ++i) {
      if (vertex_caps[i] >= 0.0) {caps_[i] = std::min(caps_[i], vertex_caps[i]);}
      vmax_[i] = std::min(vmax_[i], caps_[i]);
    }
  }
  vmax_.back() = 0.0;

  // Backward pass: every vertex must be able to brake to the next one at max_accel.
  for (std::size_t i = n - 1; i-- > 0; ) {
    const double ds = path_->vertexArcLength(i + 1) - path_->vertexArcLength(i);
    vmax_[i] = std::min(vmax_[i], std::sqrt(vmax_[i + 1] * vmax_[i + 1] + 2.0 * limits.max_accel * ds));
  }
}

double SpeedProfile::speedLimit(double s) const
{
  if (empty()) {return 0.0;}
  s = std::clamp(s, 0.0, path_->length());
  const std::size_t i = path_->segmentIndex(s);
  const double v_next = vmax_[i + 1];
  const double braking =
    std::sqrt(v_next * v_next + 2.0 * limits_.max_accel * (path_->vertexArcLength(i + 1) - s));
  const double cap = caps_.empty() ? limits_.max_speed : std::min(caps_[i], caps_[i + 1]);
  return std::min({limits_.max_speed, braking, cap});
}

}  // namespace uav_controllers
