#include "uav_controller_server/safety_filter.hpp"

#include <algorithm>
#include <cmath>

namespace uav_controller_server
{

double boxDistance(
  const Eigen::Vector3d & p, const Eigen::Vector3d & centre, const Eigen::Vector3d & half,
  Eigen::Vector3d * gradient)
{
  const Eigen::Vector3d d = p - centre;
  const Eigen::Vector3d q = d.cwiseAbs() - half;  // per axis: how far outside each face pair
  const Eigen::Vector3d sign = d.unaryExpr([](double x) {return x < 0.0 ? -1.0 : 1.0;});
  const Eigen::Vector3d out = q.cwiseMax(0.0);
  const double n = out.norm();
  if (n > 0.0) {
    if (gradient) {*gradient = out.cwiseProduct(sign) / n;}
    return n;
  }
  // Inside: out through the nearest face.
  Eigen::Index k;
  const double depth = q.maxCoeff(&k);
  if (gradient) {
    gradient->setZero();
    (*gradient)[k] = sign[k];
  }
  return depth;
}

SafetyResult filterVelocity(
  const Eigen::Vector3d & position, const Eigen::Vector3d & desired,
  const std::vector<BarrierBox> & boxes, const SafetyFilterSettings & s)
{
  SafetyResult out;
  out.least_distance = s.range;
  // Constraints a . v >= b.
  std::vector<Eigen::Vector3d> a;
  std::vector<double> b;
  for (const auto & box : boxes) {
    Eigen::Vector3d n;
    const double h = boxDistance(position, box.centre, box.half, &n);
    if (h > s.range) {continue;}
    out.least_distance = std::min(out.least_distance, h);
    a.push_back(n);
    b.push_back(n.dot(box.velocity) - s.alpha * h);
  }
  out.constraints = static_cast<int>(a.size());
  const Eigen::Vector3d lim = Eigen::Vector3d::Constant(s.max_speed);
  const Eigen::Vector3d v0 = desired.cwiseMax(-lim).cwiseMin(lim);
  out.velocity = v0;
  if (a.empty()) {return out;}
  // Speed bounds as constraints too: +-e_i . v >= -max_speed.
  for (int i = 0; i < 3; ++i) {
    Eigen::Vector3d e = Eigen::Vector3d::Zero();
    e[i] = 1.0;
    a.push_back(e);
    b.push_back(-s.max_speed);
    a.push_back(-e);
    b.push_back(-s.max_speed);
  }
  // Hildreth: minimise |v - v0|^2 / 2 subject to a_j . v >= b_j. With v = v0 + sum lambda_j
  // a_j, each step raises one multiplier (kept >= 0) to meet its own constraint exactly.
  std::vector<double> lambda(a.size(), 0.0);
  Eigen::Vector3d v = v0;
  bool met = false;
  for (int it = 0; it < std::max(1, s.iterations) && !met; ++it) {
    met = true;
    for (size_t j = 0; j < a.size(); ++j) {
      const double aa = a[j].squaredNorm();
      if (aa < 1e-12) {continue;}
      const double gap = b[j] - a[j].dot(v);  // > 0: violated
      const double next = std::max(0.0, lambda[j] + gap / aa);
      const double change = next - lambda[j];
      if (change != 0.0) {
        v += change * a[j];
        lambda[j] = next;
      }
      if (gap > 1e-6) {met = false;}
    }
  }
  out.feasible = true;
  for (size_t j = 0; j < a.size(); ++j) {
    if (a[j].dot(v) < b[j] - 1e-4) {out.feasible = false;}
  }
  out.velocity = v;
  out.active = (v - v0).norm() > 1e-6;
  return out;
}

}  // namespace uav_controller_server
