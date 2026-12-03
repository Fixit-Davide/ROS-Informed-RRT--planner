#include "uav_nav_core/collision_world.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace uav_nav_core
{

CollisionWorld::CollisionWorld(
  std::shared_ptr<const OccupancySnapshot> map, const Eigen::Vector3d & box_size,
  std::vector<Eigen::AlignedBox3d> obstacles, double overhang_reach)
: map_(std::move(map)), half_(0.5 * box_size), obstacles_(std::move(obstacles)),
  overhang_reach_(overhang_reach)
{
}

CollisionWorld CollisionWorld::withBoxSize(const Eigen::Vector3d & box_size) const
{
  CollisionWorld w(map_, box_size, obstacles_, overhang_reach_);
  w.moving_ = moving_;
  return w;
}

bool CollisionWorld::overlaps(
  const Eigen::Vector3d & p, const std::vector<Eigen::AlignedBox3d> & boxes) const
{
  for (const auto & o : boxes) {
    // Strict overlap: touching faces are free, as for voxels.
    if (((p + half_).array() > o.min().array()).all() && ((p - half_).array() < o.max().array()).all()) {
      return true;
    }
  }
  return false;
}

bool CollisionWorld::isFree(const Eigen::Vector3d & p) const
{
  return isFreeAt(p, moving_.empty() || !p.allFinite() ? 0.0 : (p - moving_.origin).norm());
}

bool CollisionWorld::isFreeAt(const Eigen::Vector3d & p, double travelled) const
{
  if (!p.allFinite()) {return false;}
  if (!moving_.empty() && overlaps(p, moving_.boxesAt(travelled))) {return false;}
  return isStaticFree(p);
}

bool CollisionWorld::isStaticFree(const Eigen::Vector3d & p) const
{
  // A NaN position would turn into an INT_MIN..INT_MAX voxel loop; FCL just said "free".
  if (!p.allFinite()) {return false;}
  if (overlaps(p, obstacles_)) {return false;}
  if (!map_ || map_->size() == 0) {return true;}
  Bonxai::CoordT c_lo, c_hi;
  if (!voxelRange(p, c_lo, c_hi)) {return false;}
  return !map_->anyOccupied(c_lo, c_hi) && !underUnseenOverhang(c_lo, c_hi);
}

bool CollisionWorld::underUnseenOverhang(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const
{
  if (overhang_reach_ <= 0.0 || !map_->tracksSeen()) {return false;}
  const int32_t reach = static_cast<int32_t>(std::ceil(overhang_reach_ / map_->resolution()));
  // Nothing occupied above the box within reach: the usual case, one chunk-level query.
  if (!map_->anyOccupied({lo.x, lo.y, hi.z + 1}, {hi.x, hi.y, hi.z + reach})) {return false;}
  for (int32_t x = lo.x; x <= hi.x; ++x) {
    for (int32_t y = lo.y; y <= hi.y; ++y) {
      // Up from the box's top layer: an obstacle before any seen voxel blocks the box.
      for (int32_t z = hi.z; z <= hi.z + reach; ++z) {
        if (z > hi.z && map_->isOccupied({x, y, z})) {return true;}
        if (map_->isSeen({x, y, z})) {break;}
      }
    }
  }
  return false;
}

bool CollisionWorld::isKnownFree(const Eigen::Vector3d & p) const
{
  Bonxai::CoordT c_lo, c_hi;
  return map_ && voxelRange(p, c_lo, c_hi) && map_->allSeen(c_lo, c_hi) && isFree(p);
}

double CollisionWorld::seenFraction(const Eigen::Vector3d & p) const
{
  if (!map_ || !map_->tracksSeen()) {return 1.0;}
  Bonxai::CoordT lo, hi;
  if (!voxelRange(p, lo, hi)) {return 0.0;}
  const double n = static_cast<double>(hi.x - lo.x + 1) * (hi.y - lo.y + 1) * (hi.z - lo.z + 1);
  return n > 0.0 ? static_cast<double>(map_->countSeen(lo, hi)) / n : 1.0;
}

bool CollisionWorld::isAboveObstacle(const Eigen::Vector3d & p, double z_floor) const
{
  Bonxai::CoordT lo, hi;
  if (!map_ || map_->size() == 0 || !voxelRange(p, lo, hi)) {return false;}
  const auto floor_z = static_cast<int32_t>(std::floor(z_floor / map_->resolution()));
  if (floor_z > lo.z - 1) {return false;}
  return map_->anyOccupied({lo.x, lo.y, floor_z}, {hi.x, hi.y, lo.z - 1});
}

std::optional<Eigen::Vector3d> firstUnseenOverObstacle(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline, double z_floor,
  double above_z, double step, double min_fraction)
{
  if (!(step > 0.0) || min_fraction <= 0.0) {return std::nullopt;}
  const auto check = [&](const Eigen::Vector3d & p) {
      return p.z() > above_z && world.isAboveObstacle(p, z_floor) &&
             world.seenFraction(p) < min_fraction;
    };
  if (polyline.size() == 1 && check(polyline.front())) {return polyline.front();}
  for (size_t i = 1; i < polyline.size(); ++i) {
    const Eigen::Vector3d & a = polyline[i - 1];
    const Eigen::Vector3d & b = polyline[i];
    const int n = std::max(1, static_cast<int>(std::ceil((b - a).norm() / step)));
    for (int k = i == 1 ? 0 : 1; k <= n; ++k) {
      const Eigen::Vector3d p = a + (b - a) * (static_cast<double>(k) / n);
      if (check(p)) {return p;}
    }
  }
  return std::nullopt;
}

std::vector<Eigen::Vector3d> shortcut(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline, double step)
{
  if (polyline.size() < 3) {return polyline;}
  std::vector<Eigen::Vector3d> out{polyline.front()};
  size_t i = 0;
  while (i + 1 < polyline.size()) {
    size_t next = i + 1;
    for (size_t j = polyline.size() - 1; j > i + 1; --j) {
      if (world.isSegmentFree(polyline[i], polyline[j], step)) {next = j; break;}
    }
    out.push_back(polyline[next]);
    i = next;
  }
  return out;
}

namespace
{

// Points of the arc tangent to the segments at `v` (incoming direction a, outgoing b, unit,
// turn angle theta) with radius r: from the tangent point on the incoming segment to the one
// on the outgoing segment, every `step` at most.
std::vector<Eigen::Vector3d> cornerArc(
  const Eigen::Vector3d & v, const Eigen::Vector3d & a, const Eigen::Vector3d & b, double theta,
  double r, double step)
{
  const double t = r * std::tan(0.5 * theta);
  const Eigen::Vector3d p_in = v - a * t, p_out = v + b * t;
  // The centre lies on the bisector of the inner angle, r / cos(theta / 2) from the vertex.
  const Eigen::Vector3d c = v + (b - a).normalized() * (r / std::cos(0.5 * theta));
  const Eigen::Vector3d u0 = p_in - c, u1 = p_out - c;
  const int n = std::max(2, static_cast<int>(std::ceil(r * theta / step)));
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(n + 1);
  const double sin_theta = std::sin(theta);
  for (int k = 0; k <= n; ++k) {
    const double f = static_cast<double>(k) / n;
    // Spherical interpolation of the radius vector, angle theta between u0 and u1.
    pts.push_back(
      c + (std::sin((1.0 - f) * theta) * u0 + std::sin(f * theta) * u1) / sin_theta);
  }
  return pts;
}

}  // namespace

std::vector<Eigen::Vector3d> roundCorners(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & polyline,
  const CornerRounding & o)
{
  if (polyline.size() < 3 || !(o.max_radius > 0.0) || !(o.step > 0.0) ||
    !(o.check_step > 0.0))
  {
    return polyline;
  }
  // Without repeated points (no direction).
  std::vector<Eigen::Vector3d> pts{polyline.front()};
  for (size_t i = 1; i < polyline.size(); ++i) {
    if ((polyline[i] - pts.back()).norm() > 1e-6) {pts.push_back(polyline[i]);}
  }
  if (pts.size() < 3) {return polyline;}

  std::vector<Eigen::Vector3d> out{pts.front()};
  for (size_t i = 1; i + 1 < pts.size(); ++i) {
    const Eigen::Vector3d in = pts[i] - pts[i - 1], next = pts[i + 1] - pts[i];
    const double len_in = in.norm(), len_out = next.norm();
    const Eigen::Vector3d a = in / len_in, b = next / len_out;
    const double theta = std::acos(std::clamp(a.dot(b), -1.0, 1.0));
    // A bend too small to matter, or a reversal (no plane, no arc).
    if (theta < o.min_turn || theta > M_PI - 1e-3) {
      out.push_back(pts[i]);
      continue;
    }
    // Each interior segment is shared by two corners: half of it each.
    const double room = std::min(i == 1 ? len_in : 0.5 * len_in, i + 2 == pts.size() ? len_out : 0.5 * len_out);
    double r = std::min(o.max_radius, room / std::tan(0.5 * theta));
    std::vector<Eigen::Vector3d> arc;
    for (; r >= o.min_radius; r *= 0.5) {
      auto candidate = cornerArc(pts[i], a, b, theta, r, o.step);
      bool free = world.isSegmentFree(out.back(), candidate.front(), o.check_step);
      for (size_t k = 1; free && k < candidate.size(); ++k) {
        free = world.isSegmentFree(candidate[k - 1], candidate[k], o.check_step);
      }
      if (free) {
        arc = std::move(candidate);
        break;
      }
    }
    if (arc.empty()) {
      out.push_back(pts[i]);
    } else {
      out.insert(out.end(), arc.begin(), arc.end());
    }
  }
  out.push_back(pts.back());
  return out;
}

std::optional<double> firstUnseen(
  const CollisionWorld & world, const ArcLengthPath & path, double s0, double s1, double step,
  double min_fraction)
{
  if (path.empty() || !(step > 0.0)) {return std::nullopt;}
  s0 = std::max(s0, 0.0);
  s1 = std::min(s1, path.length());
  for (double s = s0; s <= s1 + 1e-9; s += step) {
    if (world.seenFraction(path.position(s)) < min_fraction) {return s;}
  }
  return std::nullopt;
}

bool CollisionWorld::voxelRange(
  const Eigen::Vector3d & p, Bonxai::CoordT & c_lo, Bonxai::CoordT & c_hi) const
{
  if (!p.allFinite() || !map_) {return false;}
  // Voxel k spans [k * res, (k + 1) * res). The small epsilon keeps a box face lying exactly
  // on a voxel boundary from counting the voxel beyond it (FCL treats touching as free too).
  constexpr double kEps = 1e-9;
  const double inv = 1.0 / map_->resolution();
  const Eigen::Vector3d lo = (p - half_) * inv;
  const Eigen::Vector3d hi = (p + half_) * inv;
  // Voxel indices are int32: refuse positions that would overflow them.
  constexpr double kMaxIndex = 1e9;
  if (lo.cwiseAbs().maxCoeff() > kMaxIndex || hi.cwiseAbs().maxCoeff() > kMaxIndex) {return false;}
  c_lo = Bonxai::CoordT{
    static_cast<int32_t>(std::floor(lo.x() + kEps)),
    static_cast<int32_t>(std::floor(lo.y() + kEps)),
    static_cast<int32_t>(std::floor(lo.z() + kEps))};
  c_hi = Bonxai::CoordT{
    static_cast<int32_t>(std::ceil(hi.x() - kEps)) - 1,
    static_cast<int32_t>(std::ceil(hi.y() - kEps)) - 1,
    static_cast<int32_t>(std::ceil(hi.z() - kEps)) - 1};
  return true;
}

double CollisionWorld::clearance(const Eigen::Vector3d & p) const
{
  if (!p.allFinite()) {return 0.0;}
  double best_obstacle2 = std::numeric_limits<double>::max();
  auto boxes = obstacles_;
  if (!moving_.empty()) {
    const auto m = moving_.boxesAt((p - moving_.origin).norm());
    boxes.insert(boxes.end(), m.begin(), m.end());
  }
  for (const auto & o : boxes) {
    const Eigen::Vector3d gap = (o.min() - (p + half_)).cwiseMax((p - half_) - o.max())
      .cwiseMax(Eigen::Vector3d::Zero());
    best_obstacle2 = std::min(best_obstacle2, gap.squaredNorm());
  }
  if (!map_ || map_->size() == 0) {
    return boxes.empty() ? std::numeric_limits<double>::max() : std::sqrt(best_obstacle2);
  }
  // Box-to-voxel distance, with the voxel as a cube of edge `res` around its centre.
  const Eigen::Vector3d reach = half_ + Eigen::Vector3d::Constant(0.5 * map_->resolution());
  const Eigen::Vector3d box_min = p - half_;
  const Eigen::Vector3d box_max = p + half_;
  double best2 = best_obstacle2;
  map_->forEachChunk([&](const OccupancyChunk & b) {
      // Lower bound: distance between the box and the chunk's bounds.
      const Eigen::Vector3d gap =
        (b.min - box_max).cwiseMax(box_min - b.max).cwiseMax(Eigen::Vector3d::Zero());
      if (gap.squaredNorm() >= best2) {return true;}
      for (const auto & c : b.centres) {
        const Eigen::Vector3d d = ((c - p).cwiseAbs() - reach).cwiseMax(Eigen::Vector3d::Zero());
        best2 = std::min(best2, d.squaredNorm());
      }
      return best2 > 0.0;
    });
  return std::sqrt(best2);
}

bool CollisionWorld::isSegmentFree(
  const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const
{
  if (!hasMap()) {return true;}
  const double len = (b - a).norm();
  const int n = std::max(1, static_cast<int>(std::ceil(len / std::max(step, 1e-3))));
  for (int i = 0; i <= n; ++i) {
    if (!isFree(a + (b - a) * (static_cast<double>(i) / n))) {return false;}
  }
  return true;
}

std::optional<WayOut> findWayOut(
  const CollisionWorld & world, const Eigen::Vector3d & p, double max_distance, double margin,
  double min_z, double max_z, double step)
{
  if (world.isFree(p) || !(step > 0.0)) {return std::nullopt;}
  std::optional<WayOut> best;
  for (int k = 0; k < 9; ++k) {
    const double a = 0.25 * M_PI * (k - 1);
    const Eigen::Vector3d dir = k == 0 ? Eigen::Vector3d::UnitZ() :
      Eigen::Vector3d(std::cos(a), std::sin(a), 0.0);
    std::optional<double> first_free;
    for (double d = step; d <= max_distance + 1e-9 && (!best || d < best->distance); d += step) {
      const Eigen::Vector3d q = p + d * dir;
      if (q.z() > max_z + 1e-9 || q.z() < min_z - 1e-9) {break;}
      if (!world.isFree(q)) {
        first_free.reset();  // something behind the first free stretch: not past it
        continue;
      }
      if (!first_free) {first_free = d;}
      if (d - *first_free >= margin - 1e-9) {
        best = WayOut{q, d, k == 0};
        break;
      }
    }
  }
  return best;
}

}  // namespace uav_nav_core
