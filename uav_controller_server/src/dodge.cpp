#include "uav_controller_server/dodge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uav_controller_server
{

double separation(const Eigen::AlignedBox3d & a, const Eigen::AlignedBox3d & b)
{
  // Per axis: the gap between them (negative: how far they overlap).
  const Eigen::Vector3d gap =
    (b.min() - a.max()).cwiseMax(a.min() - b.max());
  if ((gap.array() > 0.0).any()) {return gap.cwiseMax(0.0).norm();}
  return gap.maxCoeff();
}

double moveClearance(
  const Eigen::Vector3d & base, const Eigen::Vector3d & from, const Eigen::Vector3d & to,
  double speed, double time, const std::vector<DodgeObject> & objects, const DodgeSettings & s)
{
  double least = std::numeric_limits<double>::infinity();
  const Eigen::Vector3d d = to - from;
  const double length = d.norm();
  const int steps = static_cast<int>(std::ceil(time / s.time_step - 1e-9));
  for (int k = 0; k <= steps; ++k) {
    const double t = std::min(k * s.time_step, time);
    const double moved = std::min(length, std::max(0.0, t - s.delay) * speed);
    const Eigen::Vector3d along =
      length > 1e-9 ? Eigen::Vector3d(d * (moved / length)) : Eigen::Vector3d::Zero();
    const Eigen::Vector3d at = base + from + along;
    const Eigen::AlignedBox3d vehicle(at - s.half, at + s.half);
    for (const auto & o : objects) {
      const Eigen::Vector3d c = o.centre + o.velocity * t;
      Eigen::AlignedBox3d box(c - o.half, c + o.half);
      if (!o.floating) {box.min().z() = std::min(box.min().z(), s.ground_z);}
      least = std::min(least, separation(vehicle, box));
    }
  }
  return least;
}

DodgeChoice chooseDodge(
  const Eigen::Vector3d & base, const Eigen::Vector3d & offset, const Eigen::Vector3d & previous,
  const std::vector<DodgeObject> & objects, const DodgeSettings & s,
  const std::function<bool(const Eigen::Vector3d &)> & free)
{
  DodgeChoice out;
  out.target = offset;
  out.here_free = offset.norm() < 1e-9 || free(base + offset);
  if (objects.empty()) {
    out.clearance = std::numeric_limits<double>::infinity();
    return out;
  }
  // The vehicle can fly from `from` to `to` (offsets): within the floor and ceiling, through
  // free space.
  auto feasible = [&](const Eigen::Vector3d & from, const Eigen::Vector3d & to) {
      const double z = base.z() + to.z();
      if (z < s.floor - 1e-9 || z > s.ceiling + 1e-9) {return false;}
      const double length = (to - from).norm();
      const int n = std::max(1, static_cast<int>(std::ceil(length / s.free_step)));
      for (int i = 1; i <= n; ++i) {
        if (!free(base + from + (to - from) * (static_cast<double>(i) / n))) {return false;}
      }
      return true;
    };
  const double longer = s.horizon + s.after;
  const double stay = moveClearance(base, offset, offset, s.speed, s.horizon, objects, s);
  out.clearance = stay;
  out.back_ok = moveClearance(
    base, offset, Eigen::Vector3d::Zero(), s.return_speed, longer, objects, s) >= 0.0 &&
    feasible(offset, Eigen::Vector3d::Zero());
  out.threat = stay < 0.0;
  if (!out.threat) {return out;}
  // A dodge underway keeps its target while that stays clear (a new one of about the same
  // clearance every scan would zigzag).
  if ((previous - offset).norm() > 1e-9 && feasible(offset, previous)) {
    const double clear = moveClearance(base, offset, previous, s.speed, longer, objects, s);
    if (clear >= 0.0) {
      out.target = previous;
      out.clearance = clear;
      return out;
    }
  }

  std::vector<Eigen::Vector3d> candidates{offset, Eigen::Vector3d::Zero(), previous};
  for (int i = 0; i < 8; ++i) {
    const double a = M_PI / 4.0 * i;
    for (const double d : s.lateral) {
      candidates.emplace_back(d * std::cos(a), d * std::sin(a), offset.z());
    }
  }
  for (const double dz : s.vertical) {
    candidates.emplace_back(offset.x(), offset.y(), dz);
  }
  double best = -std::numeric_limits<double>::infinity();
  for (const auto & c : candidates) {
    if ((c - offset).norm() > 1e-9 ? !feasible(offset, c) : !out.here_free) {continue;}
    const double clear = moveClearance(base, offset, c, s.speed, longer, objects, s);
    // Clearest first (up to cap), then the shortest move, nearest the path.
    const double score = std::min(clear, s.cap) - 0.1 * (c - offset).norm() - 0.05 * c.norm();
    if (score > best) {
      best = score;
      out.target = c;
      out.clearance = clear;
    }
  }
  return out;
}

}  // namespace uav_controller_server
