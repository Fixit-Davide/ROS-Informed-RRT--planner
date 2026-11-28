#include "uav_nav_core/arc_length_path.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace uav_nav_core
{

ArcLengthPath::ArcLengthPath(const std::vector<Eigen::Vector3d> & points)
{
  for (const auto & p : points) {
    if (points_.empty() || (p - points_.back()).norm() > 1e-6) {points_.push_back(p);}
  }
  if (points_.size() < 2) {
    points_.clear();
    return;
  }
  s_.assign(points_.size(), 0.0);
  for (std::size_t i = 1; i < points_.size(); ++i) {
    s_[i] = s_[i - 1] + (points_[i] - points_[i - 1]).norm();
  }
}

std::size_t ArcLengthPath::segmentIndex(double s) const
{
  if (empty()) {return 0;}
  const auto it = std::upper_bound(s_.begin(), s_.end(), s);
  const std::size_t i = static_cast<std::size_t>(std::distance(s_.begin(), it));
  return std::clamp<std::size_t>(i == 0 ? 0 : i - 1, 0, points_.size() - 2);
}

Eigen::Vector3d ArcLengthPath::position(double s) const
{
  if (empty()) {return points_.empty() ? Eigen::Vector3d::Zero() : points_.front();}
  s = std::clamp(s, 0.0, length());
  const std::size_t i = segmentIndex(s);
  const double ds = s_[i + 1] - s_[i];
  const double t = ds > 0.0 ? (s - s_[i]) / ds : 0.0;
  return points_[i] + t * (points_[i + 1] - points_[i]);
}

Eigen::Vector3d ArcLengthPath::tangent(double s) const
{
  if (empty()) {return Eigen::Vector3d::UnitX();}
  const std::size_t i = segmentIndex(std::clamp(s, 0.0, length()));
  return (points_[i + 1] - points_[i]).normalized();
}

double ArcLengthPath::project(const Eigen::Vector3d & p) const
{
  if (empty()) {return 0.0;}
  double best_s = 0.0;
  double best_d = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i + 1 < points_.size(); ++i) {
    const Eigen::Vector3d d = points_[i + 1] - points_[i];
    const double len2 = d.squaredNorm();
    const double t = std::clamp((p - points_[i]).dot(d) / len2, 0.0, 1.0);
    const double dist = (points_[i] + t * d - p).squaredNorm();
    if (dist < best_d) {
      best_d = dist;
      best_s = s_[i] + t * std::sqrt(len2);
    }
  }
  return best_s;
}

std::vector<Eigen::Vector3d> ArcLengthPath::slice(double s0, double s1) const
{
  std::vector<Eigen::Vector3d> out;
  if (empty()) {return out;}
  s0 = std::clamp(s0, 0.0, length());
  s1 = std::clamp(s1, s0, length());
  out.push_back(position(s0));
  for (std::size_t i = 0; i < points_.size(); ++i) {
    if (s_[i] > s0 && s_[i] < s1) {out.push_back(points_[i]);}
  }
  out.push_back(position(s1));
  return out;
}

}  // namespace uav_nav_core
