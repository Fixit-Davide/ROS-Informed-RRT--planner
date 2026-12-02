#include "uav_nav_core/distance_field.hpp"

#include "uav_nav_core/polyline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace uav_nav_core
{

namespace
{

// Squared distance transform of one line (Felzenszwalb and Huttenlocher 2012): f holds the
// squared distances in cells (kFar: no obstacle on the line yet), d gets the lower envelope of
// the parabolas f[q] + (x - q)^2.
constexpr double kFar = 1e12;

void transform1d(
  const std::vector<double> & f, std::vector<double> & d, std::vector<int> & v,
  std::vector<double> & z, int n)
{
  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<double>::infinity();
  z[1] = std::numeric_limits<double>::infinity();
  for (int q = 1; q < n; ++q) {
    double s;
    while (true) {
      const int p = v[k];
      s = ((f[q] + static_cast<double>(q) * q) - (f[p] + static_cast<double>(p) * p)) /
        (2.0 * (q - p));
      if (s <= z[k] && k > 0) {--k; continue;}
      break;
    }
    if (s <= z[k]) {
      // k == 0 and the new parabola is lower everywhere left of the old one's start.
      v[0] = q;
      z[1] = std::numeric_limits<double>::infinity();
      continue;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<double>::infinity();
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    const double dq = q - v[k];
    d[q] = dq * dq + f[v[k]];
  }
}

}  // namespace

DistanceField::DistanceField(
  const OccupancySnapshot * map, const std::vector<Eigen::AlignedBox3d> & boxes,
  const Eigen::Vector3d & min, const Eigen::Vector3d & max, double resolution,
  double max_distance)
: res_(resolution), max_distance_(std::max(max_distance, 0.0))
{
  if (!(resolution > 0.0) || !min.allFinite() || !max.allFinite() || (max.array() < min.array()).any()) {
    return;
  }
  pad_ = static_cast<int>(std::ceil(max_distance_ / res_));
  min_ = min - Eigen::Vector3d::Constant(pad_ * res_);
  for (int i = 0; i < 3; ++i) {
    n_[i] = static_cast<int>(std::floor((max[i] - min[i]) / res_ + 1e-9)) + 1 + 2 * pad_;
  }
  const size_t size = static_cast<size_t>(n_[0]) * n_[1] * n_[2];
  d_.assign(size, static_cast<float>(kFar));
  const Eigen::Vector3d top = min_ + Eigen::Vector3d(n_[0] - 1, n_[1] - 1, n_[2] - 1) * res_;
  const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.5 * res_);
  auto cellOf = [&](const Eigen::Vector3d & p) {
      return Eigen::Vector3i(
        static_cast<int>(std::lround((p.x() - min_.x()) / res_)),
        static_cast<int>(std::lround((p.y() - min_.y()) / res_)),
        static_cast<int>(std::lround((p.z() - min_.z()) / res_)));
    };
  auto inside = [&](const Eigen::Vector3i & c) {
      return (c.array() >= 0).all() && c.x() < n_[0] && c.y() < n_[1] && c.z() < n_[2];
    };
  if (map) {
    map->forEachChunk([&](const OccupancyChunk & chunk) {
        if ((chunk.max.array() < (min_ - half).array()).any() ||
          (chunk.min.array() > (top + half).array()).any())
        {
          return true;
        }
        for (const auto & c : chunk.centres) {
          const Eigen::Vector3i cell = cellOf(c);
          if (inside(cell)) {d_[index(cell)] = 0.0f;}
        }
        return true;
      });
  }
  for (const auto & b : boxes) {
    const Eigen::Vector3i lo = cellOf(b.min()).cwiseMax(0);
    const Eigen::Vector3i hi = cellOf(b.max()).cwiseMin(Eigen::Vector3i(n_[0] - 1, n_[1] - 1, n_[2] - 1));
    for (int z = lo.z(); z <= hi.z(); ++z) {
      for (int y = lo.y(); y <= hi.y(); ++y) {
        for (int x = lo.x(); x <= hi.x(); ++x) {d_[index({x, y, z})] = 0.0f;}
      }
    }
  }

  // One pass per axis over the squared distances in cells.
  const int longest = std::max({n_[0], n_[1], n_[2]});
  std::vector<double> f(longest), out(longest), z(longest + 1);
  std::vector<int> v(longest);
  const std::array<int, 3> stride{1, n_[0], n_[0] * n_[1]};
  for (int axis = 0; axis < 3; ++axis) {
    const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
    const int n = n_[axis];
    for (int j = 0; j < n_[a2]; ++j) {
      for (int i = 0; i < n_[a1]; ++i) {
        const size_t base = static_cast<size_t>(i) * stride[a1] + static_cast<size_t>(j) * stride[a2];
        for (int q = 0; q < n; ++q) {f[q] = d_[base + static_cast<size_t>(q) * stride[axis]];}
        transform1d(f, out, v, z, n);
        for (int q = 0; q < n; ++q) {d_[base + static_cast<size_t>(q) * stride[axis]] = out[q];}
      }
    }
  }
  const float cap = static_cast<float>(max_distance_);
  for (auto & x : d_) {
    x = x >= 0.5 * kFar ? cap : std::min(cap, static_cast<float>(res_ * std::sqrt(static_cast<double>(x))));
  }
}

double DistanceField::distance(const Eigen::Vector3d & p) const
{
  if (d_.empty() || !p.allFinite()) {return max_distance_;}
  Eigen::Vector3i c;
  for (int i = 0; i < 3; ++i) {
    const double x = (p[i] - min_[i]) / res_;
    if (x < -0.5 || x > n_[i] - 0.5) {return max_distance_;}
    c[i] = std::clamp(static_cast<int>(std::lround(x)), 0, n_[i] - 1);
  }
  return d_[index(c)];
}

Eigen::Vector3d DistanceField::gradient(const Eigen::Vector3d & p) const
{
  if (d_.empty() || !p.allFinite()) {return Eigen::Vector3d::Zero();}
  Eigen::Vector3d g;
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d h = Eigen::Vector3d::Zero();
    h[i] = res_;
    g[i] = (distance(p + h) - distance(p - h)) / (2.0 * res_);
  }
  const double n = g.norm();
  return n > 1e-6 ? Eigen::Vector3d(g / n) : Eigen::Vector3d::Zero();
}

std::vector<Eigen::Vector3d> keepClear(
  const CollisionWorld & world, const DistanceField & field,
  const std::vector<Eigen::Vector3d> & path, const Eigen::Vector3d & min,
  const Eigen::Vector3d & max, const KeepClearOptions & o)
{
  if (path.size() < 2 || field.empty() || !(o.distance > 0.0) || o.iterations <= 0) {return path;}
  auto pts = densify(path, std::max(o.spacing, 0.05));
  if (pts.size() < 3) {return path;}
  const double half = 0.5 * std::min(world.boxSize().x(), world.boxSize().y());
  const auto inside = [&](const Eigen::Vector3d & p) {
      return (p.array() >= min.array()).all() && (p.array() <= max.array()).all();
    };
  for (int it = 0; it < o.iterations; ++it) {
    bool moved = false;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      const Eigen::Vector3d & p = pts[i];
      const double c = field.distance(p) - half;
      Eigen::Vector3d q = p + o.smoothing * (0.5 * (pts[i - 1] + pts[i + 1]) - p);
      if (c < o.distance) {
        q += o.step * (1.0 - std::max(c, 0.0) / o.distance) * field.gradient(p);
      }
      if ((q - p).squaredNorm() < 1e-8 || !inside(q) || !world.isFree(q) ||
        !world.isSegmentFree(pts[i - 1], q, o.check_step) ||
        !world.isSegmentFree(q, pts[i + 1], o.check_step))
      {
        continue;
      }
      pts[i] = q;
      moved = true;
    }
    if (!moved) {break;}
  }
  // Drop the points a straight cut can replace: within tolerance of each and free.
  std::vector<Eigen::Vector3d> out{pts.front()};
  size_t i = 0;
  while (i + 1 < pts.size()) {
    size_t j = i + 1;
    while (j + 1 < pts.size()) {
      const size_t k = j + 1;
      const Eigen::Vector3d a = pts[i], d = pts[k] - a;
      const double len2 = d.squaredNorm();
      bool close = true;
      for (size_t m = i + 1; m < k && close; ++m) {
        const double t = len2 > 0.0 ? std::clamp((pts[m] - a).dot(d) / len2, 0.0, 1.0) : 0.0;
        close = (a + t * d - pts[m]).norm() <= o.tolerance;
      }
      if (!close || !world.isSegmentFree(a, pts[k], o.check_step)) {break;}
      j = k;
    }
    out.push_back(pts[j]);
    i = j;
  }
  return out;
}

double ClearancePenalty::at(const Eigen::Vector3d & p) const
{
  if (!active()) {return 0.0;}
  const double c = std::clamp(field->distance(p) - half_width, 0.0, distance);
  const double f = 1.0 - c / distance;
  return f * f;
}

double ClearancePenalty::mean(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const
{
  if (!active()) {return 0.0;}
  const Eigen::Vector3d d = b - a;
  const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / std::max(step, 1e-3))));
  double sum = 0.0;
  for (int i = 1; i <= n; ++i) {sum += at(a + d * (static_cast<double>(i) / n));}
  return sum / n;
}

double ClearancePenalty::worst(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double step) const
{
  if (!active()) {return 0.0;}
  const Eigen::Vector3d d = b - a;
  const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / std::max(step, 1e-3))));
  double w = 0.0;
  for (int i = 0; i <= n; ++i) {w = std::max(w, at(a + d * (static_cast<double>(i) / n)));}
  return w;
}

}  // namespace uav_nav_core
