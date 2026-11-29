#include "uav_behavior_server/behaviors.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uav_behavior_server
{

double climbAltitude(
  const uav_nav_core::CollisionWorld & world, const Eigen::Vector3d & p, double z_max,
  double step, bool require_seen)
{
  step = std::max(step, 0.01);
  double best = p.z();
  for (double z = p.z() + step; z <= z_max + 1e-9; z += step) {
    const Eigen::Vector3d q(p.x(), p.y(), std::min(z, z_max));
    if (!(require_seen ? world.isKnownFree(q) : world.isFree(q))) {break;}
    best = q.z();
  }
  return best;
}

std::vector<Eigen::Vector3d> backUpPath(
  const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & history,
  const Eigen::Vector3d & position, double distance, double step)
{
  if (history.empty() || !(distance > 0.0)) {return {};}
  step = std::max(step, 0.01);
  // The history point closest to where the vehicle is.
  size_t k = history.size() - 1;
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < history.size(); ++i) {
    const double d = (history[i] - position).norm();
    if (d < best) {
      best = d;
      k = i;
    }
  }
  // Candidate way back: position, history[k], history[k-1], ... up to `distance`.
  std::vector<Eigen::Vector3d> way{position};
  double len = 0.0;
  for (size_t i = k + 1; i-- > 0 && len < distance;) {
    const Eigen::Vector3d & q = history[i];
    const double seg = (q - way.back()).norm();
    if (seg < 1e-6) {continue;}
    if (len + seg > distance) {
      way.push_back(way.back() + (q - way.back()) * ((distance - len) / seg));
      len = distance;
      break;
    }
    way.push_back(q);
    len += seg;
  }
  // Walk it at `step` and keep the part that is still free, minus one step.
  std::vector<Eigen::Vector3d> out{position};
  double last_free = 0.0, walked = 0.0;
  bool blocked = false;
  for (size_t i = 1; i < way.size() && !blocked; ++i) {
    const Eigen::Vector3d a = way[i - 1], d = way[i] - way[i - 1];
    const double seg = d.norm();
    for (double s = step; s <= seg + 1e-9; s += step) {
      if (!world.isFree(a + d * (std::min(s, seg) / seg))) {
        blocked = true;
        break;
      }
      last_free = walked + std::min(s, seg);
    }
    walked += seg;
  }
  const double keep = blocked ? std::max(0.0, last_free - step) : len;
  if (keep < 1e-6) {return {};}
  double acc = 0.0;
  for (size_t i = 1; i < way.size(); ++i) {
    const double seg = (way[i] - way[i - 1]).norm();
    if (acc + seg >= keep - 1e-9) {
      out.push_back(way[i - 1] + (way[i] - way[i - 1]) * ((keep - acc) / seg));
      break;
    }
    out.push_back(way[i]);
    acc += seg;
  }
  return out;
}

void Trail::add(const Eigen::Vector3d & p)
{
  if (!p.allFinite()) {return;}
  if (!points_.empty() && (p - points_.back()).norm() < spacing_) {return;}
  points_.push_back(p);
  while (points_.size() > 2 && length() > max_length_) {points_.erase(points_.begin());}
}

void Trail::truncateAt(const Eigen::Vector3d & p)
{
  if (points_.empty()) {return;}
  size_t k = 0;
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < points_.size(); ++i) {
    const double d = (points_[i] - p).norm();
    if (d < best) {
      best = d;
      k = i;
    }
  }
  points_.resize(k + 1);
}

double Trail::length() const
{
  double l = 0.0;
  for (size_t i = 1; i < points_.size(); ++i) {l += (points_[i] - points_[i - 1]).norm();}
  return l;
}

}  // namespace uav_behavior_server
