#include "uav_planners/astar.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <queue>
#include <utility>

#include "uav_nav_core/polyline.hpp"

namespace uav_planners
{

namespace
{

// Lattice over the planning bounds, with lazily evaluated node validity.
class Lattice
{
public:
  Lattice(
    const CollisionWorld & world, const Eigen::Vector3d & min, const Eigen::Vector3d & max,
    double res)
  : world_(world), min_(min), res_(res)
  {
    for (int i = 0; i < 3; ++i) {
      n_[i] = std::max(1, static_cast<int>(std::floor((max[i] - min[i]) / res + 1e-9)) + 1);
    }
    valid_.assign(size(), kUnknown);
  }

  // 1 - the fraction of the robot box at the node that has been seen (cached).
  float unseen(int32_t idx)
  {
    if (unseen_.empty()) {unseen_.assign(size(), -1.0f);}
    if (unseen_[idx] < 0.0f) {
      unseen_[idx] = static_cast<float>(1.0 - world_.seenFraction(position(cell(idx))));
    }
    return unseen_[idx];
  }

  size_t size() const {return static_cast<size_t>(n_[0]) * n_[1] * n_[2];}
  bool inside(const Eigen::Vector3i & c) const
  {
    return (c.array() >= 0).all() && c.x() < n_[0] && c.y() < n_[1] && c.z() < n_[2];
  }
  int32_t index(const Eigen::Vector3i & c) const {return (c.z() * n_[1] + c.y()) * n_[0] + c.x();}
  Eigen::Vector3i cell(int32_t idx) const
  {
    return {idx % n_[0], (idx / n_[0]) % n_[1], idx / (n_[0] * n_[1])};
  }
  Eigen::Vector3d position(const Eigen::Vector3i & c) const {return min_ + c.cast<double>() * res_;}
  Eigen::Vector3i nearest(const Eigen::Vector3d & p) const
  {
    Eigen::Vector3i c;
    for (int i = 0; i < 3; ++i) {
      c[i] = std::clamp(static_cast<int>(std::lround((p[i] - min_[i]) / res_)), 0, n_[i] - 1);
    }
    return c;
  }
  bool valid(int32_t idx)
  {
    if (valid_[idx] == kUnknown) {
      valid_[idx] = world_.isFree(position(cell(idx))) ? kFree : kBlocked;
    }
    return valid_[idx] == kFree;
  }

  // Closest valid node within `radius` of p (ties: lowest index), if any. Below p counts
  // down_weight times as far: a goal in an obstacle's box is moved up or aside rather than
  // under it (a person in the way at 2 m is not flown under at 1 m).
  std::optional<Eigen::Vector3i> snap(const Eigen::Vector3d & p, double radius, double down_weight)
  {
    const Eigen::Vector3i c0 = nearest(p);
    if (valid(index(c0))) {return c0;}
    const int r = static_cast<int>(std::ceil(radius / res_));
    std::vector<std::pair<double, Eigen::Vector3i>> candidates;
    for (int dz = -r; dz <= r; ++dz) {
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          const Eigen::Vector3i c = c0 + Eigen::Vector3i(dx, dy, dz);
          if (!inside(c)) {continue;}
          const Eigen::Vector3d v = position(c) - p;
          if (v.norm() > radius) {continue;}
          const double vz = v.z() < 0.0 ? down_weight * v.z() : v.z();
          candidates.emplace_back(std::hypot(v.x(), v.y(), vz), c);
        }
      }
    }
    std::stable_sort(
      candidates.begin(), candidates.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});
    for (const auto & [d, c] : candidates) {
      if (valid(index(c))) {return c;}
    }
    return std::nullopt;
  }

private:
  static constexpr uint8_t kUnknown = 0, kFree = 1, kBlocked = 2;
  const CollisionWorld & world_;
  Eigen::Vector3d min_;
  double res_;
  std::array<int, 3> n_{};
  std::vector<uint8_t> valid_;
  std::vector<float> unseen_;
};

}  // namespace

uav_nav_core::ClearancePenalty AStar::clearancePenalty(
  const CollisionWorld & world, const uav_nav_core::DistanceField * field) const
{
  uav_nav_core::ClearancePenalty p;
  if (options_.clearance_weight > 0.0) {p.field = field;}
  p.distance = options_.clearance_distance;
  p.half_width = 0.5 * std::min(world.boxSize().x(), world.boxSize().y());
  return p;
}

double AStar::segmentCost(
  const CollisionWorld & world, const Eigen::Vector3d & a, const Eigen::Vector3d & b,
  const uav_nav_core::DistanceField * field) const
{
  const Eigen::Vector3d d = b - a;
  const double len = d.norm();
  double cost = len + (d.z() > 0.0 ? options_.climb_weight * d.z() : -options_.descent_weight * d.z());
  if (len <= 0.0) {return cost;}
  double factor = 1.0;
  if (options_.unseen_weight > 0.0) {
    // Mean unseen fraction at points every lattice step along it, its end included.
    const int n = std::max(1, static_cast<int>(std::ceil(len / options_.resolution)));
    double unseen = 0.0;
    for (int i = 1; i <= n; ++i) {
      unseen += 1.0 - world.seenFraction(a + d * (static_cast<double>(i) / n));
    }
    factor += options_.unseen_weight * unseen / n;
  }
  const auto penalty = clearancePenalty(world, field);
  if (penalty.active()) {
    factor += options_.clearance_weight * penalty.mean(a, b, options_.resolution);
  }
  return cost * factor;
}

std::vector<Eigen::Vector3d> AStar::shortcutByCost(
  const CollisionWorld & world, const std::vector<Eigen::Vector3d> & chain,
  const uav_nav_core::DistanceField * field) const
{
  if (chain.size() < 3) {return chain;}
  // cost_to[k]: cost along the chain from its start to point k.
  std::vector<double> cost_to(chain.size(), 0.0);
  for (size_t k = 1; k < chain.size(); ++k) {
    cost_to[k] = cost_to[k - 1] + segmentCost(world, chain[k - 1], chain[k], field);
  }
  // With the clearance cost, a shortcut also must not pass closer to an obstacle than the
  // chain it replaces: by cost alone, grazing a pillar's corner for a short stretch is cheaper
  // than keeping clear along its whole side. worst[k]: the highest clearance penalty along
  // chain segment k-1 -> k, sampled every shortcut_step.
  const auto penalty = clearancePenalty(world, field);
  const bool clear_on = penalty.active();
  const auto worstAlong = [&](const Eigen::Vector3d & a, const Eigen::Vector3d & b) {
      return penalty.worst(a, b, options_.shortcut_step);
    };
  std::vector<double> worst(chain.size(), 0.0);
  if (clear_on) {
    for (size_t k = 1; k < chain.size(); ++k) {worst[k] = worstAlong(chain[k - 1], chain[k]);}
  }
  const auto keepsClear = [&](size_t i, size_t j) {
      if (!clear_on) {return true;}
      double replaced = 0.0;
      for (size_t k = i + 1; k <= j; ++k) {replaced = std::max(replaced, worst[k]);}
      return worstAlong(chain[i], chain[j]) <= replaced + 1e-6;
    };
  std::vector<Eigen::Vector3d> out{chain.front()};
  size_t i = 0;
  while (i + 1 < chain.size()) {
    size_t next = i + 1;
    for (size_t j = chain.size() - 1; j > i + 1; --j) {
      if (segmentCost(world, chain[i], chain[j], field) <= cost_to[j] - cost_to[i] + 1e-6 &&
        keepsClear(i, j) && world.isSegmentFree(chain[i], chain[j], options_.shortcut_step))
      {
        next = j;
        break;
      }
    }
    out.push_back(chain[next]);
    i = next;
  }
  return out;
}

AStarResult AStar::plan(
  const CollisionWorld & world, const Eigen::Vector3d & bounds_min,
  const Eigen::Vector3d & bounds_max, const Eigen::Vector3d & start,
  const Eigen::Vector3d & goal) const
{
  AStarResult out;
  if (!start.allFinite() || !goal.allFinite()) {return out;}
  const double res = options_.resolution;
  Lattice lat(world, bounds_min, bounds_max, res);

  const auto s_cell = lat.snap(start, options_.snap_radius, options_.snap_down_weight);
  const auto g_cell = lat.snap(goal, options_.snap_radius, options_.snap_down_weight);
  if (!s_cell || !g_cell) {return out;}
  const int32_t s_idx = lat.index(*s_cell), g_idx = lat.index(*g_cell);
  const Eigen::Vector3d g_pos = lat.position(*g_cell);

  // Distance field on the lattice's own nodes, around the start and the goal.
  std::optional<uav_nav_core::DistanceField> field;
  std::vector<float> penalty;
  if (options_.clearance_weight > 0.0 && world.map() && world.map()->size() > 0) {
    const auto t0 = std::chrono::steady_clock::now();
    const Eigen::Vector3d grow = Eigen::Vector3d::Constant(options_.clearance_window);
    Eigen::Vector3d lo = (start.cwiseMin(goal) - grow).cwiseMax(bounds_min);
    const Eigen::Vector3d hi = (start.cwiseMax(goal) + grow).cwiseMin(bounds_max);
    lo = bounds_min + ((lo - bounds_min) / res).array().floor().matrix() * res;
    const double half = 0.5 * std::min(world.boxSize().x(), world.boxSize().y());
    field.emplace(
      world.map().get(), world.obstacles(), lo, hi.cwiseMax(lo), res,
      options_.clearance_distance + half);
    penalty.assign(lat.size(), -1.0f);
    out.field_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }
  const auto node_penalty = clearancePenalty(world, field ? &*field : nullptr);
  const auto clearanceFactor = [&](int32_t idx) {
      if (!field) {return 0.0f;}
      if (penalty[idx] < 0.0f) {
        penalty[idx] = static_cast<float>(node_penalty.at(lat.position(lat.cell(idx))));
      }
      return static_cast<float>(options_.clearance_weight) * penalty[idx];
    };

  // A diagonal move sweeps the box across the cube spanned by its two nodes. When the
  // lattice step is at most the box size, the boxes at the cube's corners cover that whole
  // volume, so the move is collision free exactly when every corner node is valid (no corner
  // cutting). `corners` lists the corners other than the two end nodes.
  struct Move
  {
    Eigen::Vector3i d;
    float cost;
    std::vector<Eigen::Vector3i> corners;
  };
  std::vector<Move> moves;
  for (int dz = -1; dz <= 1; ++dz) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (!dx && !dy && !dz) {continue;}
        const double vertical = dz > 0 ? options_.climb_weight * res : dz < 0 ? options_.descent_weight * res : 0.0;
        Move m{{dx, dy, dz}, static_cast<float>(res * std::sqrt(dx * dx + dy * dy + dz * dz) + vertical), {}};
        for (int mask = 1; mask < 7; ++mask) {
          const Eigen::Vector3i e((mask & 1) ? dx : 0, (mask & 2) ? dy : 0, (mask & 4) ? dz : 0);
          if (e != Eigen::Vector3i::Zero() && e != m.d &&
            std::find(m.corners.begin(), m.corners.end(), e) == m.corners.end())
          {
            m.corners.push_back(e);
          }
        }
        moves.push_back(std::move(m));
      }
    }
  }

  // A*: a slightly inflated heuristic breaks ties towards the goal (1e-3 longer paths at most).
  constexpr float kTieBreak = 1.001f;
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> g(lat.size(), inf);
  std::vector<int32_t> parent(lat.size(), -1);
  std::vector<uint8_t> closed(lat.size(), 0);
  using Entry = std::pair<float, int32_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  auto h = [&](const Eigen::Vector3i & c) {
      const Eigen::Vector3d d = g_pos - lat.position(c);
      const double vertical = d.z() > 0.0 ? options_.climb_weight * d.z() : -options_.descent_weight * d.z();
      return kTieBreak * static_cast<float>(d.norm() + vertical);
    };
  g[s_idx] = 0.0f;
  open.emplace(h(*s_cell), s_idx);

  bool found = false;
  while (!open.empty()) {
    const auto [f, idx] = open.top();
    open.pop();
    if (closed[idx]) {continue;}
    closed[idx] = 1;
    if (++out.expansions > options_.max_expansions) {break;}
    if (idx == g_idx) {found = true; break;}
    const Eigen::Vector3i c = lat.cell(idx);
    for (const auto & m : moves) {
      const Eigen::Vector3i nc = c + m.d;
      if (!lat.inside(nc)) {continue;}
      const int32_t nidx = lat.index(nc);
      if (closed[nidx] || !lat.valid(nidx)) {continue;}
      bool swept_free = true;
      for (const auto & e : m.corners) {
        const Eigen::Vector3i cc = c + e;
        if (!lat.inside(cc) || !lat.valid(lat.index(cc))) {swept_free = false; break;}
      }
      if (!swept_free) {continue;}
      float factor = 1.0f + clearanceFactor(nidx);
      if (options_.unseen_weight > 0.0) {
        factor += static_cast<float>(options_.unseen_weight) * lat.unseen(nidx);
      }
      const float ng = g[idx] + m.cost * factor;
      if (ng < g[nidx]) {
        g[nidx] = ng;
        parent[nidx] = idx;
        open.emplace(ng + h(nc), nidx);
      }
    }
  }
  if (!found) {return out;}

  // Node chain start -> goal, with the exact start (the drone is there) and the exact goal
  // when it is itself a valid position.
  std::vector<Eigen::Vector3d> chain;
  for (int32_t idx = g_idx; idx != -1; idx = parent[idx]) {chain.push_back(lat.position(lat.cell(idx)));}
  std::reverse(chain.begin(), chain.end());
  if ((chain.front() - start).norm() > 1e-9) {chain.insert(chain.begin(), start);}
  if (world.isFree(goal) && (chain.back() - goal).norm() > 1e-9) {chain.push_back(goal);}

  // Line-of-sight shortcutting: from each kept point jump to the farthest visible one (and,
  // with unseen or clearance weight, not costlier than the chain it replaces).
  out.path = options_.unseen_weight > 0.0 || field ?
    shortcutByCost(world, chain, field ? &*field : nullptr) :
    uav_nav_core::shortcut(world, chain, options_.shortcut_step);
  out.length = uav_nav_core::polylineLength(out.path);
  out.success = true;
  return out;
}

}  // namespace uav_planners
