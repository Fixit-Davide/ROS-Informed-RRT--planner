#include "uav_controllers/point_mass_mpc.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <casadi/casadi.hpp>

namespace uav_controllers
{

namespace
{

using casadi::DM;
using casadi::SX;
using casadi::Slice;

// Unit directions that approximate a disc |x| <= r by |d_i . x| <= r: `sides` / 2 of them.
std::vector<std::pair<double, double>> directions(int sides)
{
  std::vector<std::pair<double, double>> d;
  for (int i = 0; i < sides / 2; ++i) {
    const double t = 2.0 * M_PI * i / sides;
    d.emplace_back(std::cos(t), std::sin(t));
  }
  return d;
}

// Constraints g <= 0: |d . xy| <= bound + slack and |z| <= bound + slack.
void addBall(
  std::vector<SX> & g, const SX & x, const SX & bound, const SX & slack,
  const std::vector<std::pair<double, double>> & dirs)
{
  for (const auto & [c, s] : dirs) {
    const SX proj = c * x(0) + s * x(1);
    g.push_back(proj - slack - bound);
    g.push_back(-proj - slack - bound);
  }
  g.push_back(x(2) - slack - bound);
  g.push_back(-x(2) - slack - bound);
}

constexpr double kSlackQuadratic = 1e5;
constexpr double kSlackLinear = 1e5;

}  // namespace

std::string validate(const MpcParams & p)
{
  if (p.horizon_steps < 2 || p.horizon_steps > 100) {return "horizon_steps must be in [2, 100]";}
  if (!(p.step > 0.0) || p.step > 1.0) {return "step must be in (0, 1] s";}
  if (!(p.weight_position > 0.0) || !(p.weight_velocity >= 0.0) || !(p.weight_accel >= 0.0) ||
    !(p.weight_jerk > 0.0) || !(p.terminal_weight >= 1.0))
  {
    return "weight_position and weight_jerk must be > 0, weight_velocity and weight_accel >= 0, "
           "terminal_weight >= 1";
  }
  if (!(p.max_deviation > 0.0) || !(p.max_tilt > 0.0) || !(p.max_tilt < 1.2) ||
    !(p.max_vertical_accel > 0.0) || !(p.max_jerk > 0.0))
  {
    return "max_deviation, max_vertical_accel and max_jerk must be > 0, max_tilt in (0, 1.2)";
  }
  return {};
}

PointState integrate(const PointState & x, const Eigen::Vector3d & jerk, double dt)
{
  PointState n;
  n.p = x.p + dt * x.v + 0.5 * dt * dt * x.a + dt * dt * dt / 6.0 * jerk;
  n.v = x.v + dt * x.a + 0.5 * dt * dt * jerk;
  n.a = x.a + dt * jerk;
  return n;
}

struct PointMassMpc::Impl
{
  casadi::Function data;    // (x0, ref, bounds) -> (gradient at z = 0, upper bounds of A z)
  casadi::Function solver;  // qpOASES
  casadi::Dict opts;
  std::string plugin;
  DM h, a;
  int nz{0}, ng{0};
  std::vector<double> warm;

  // A new solver, without memory of past problems.
  casadi::Function makeSolver() const
  {
    return casadi::conic(
      "point_mass_mpc", plugin, {{"h", h.sparsity()}, {"a", a.sparsity()}}, opts);
  }
};

PointMassMpc::PointMassMpc(const MpcParams & params)
: params_(params), impl_(std::make_unique<Impl>())
{
  const auto err = validate(params_);
  if (!err.empty()) {throw std::invalid_argument(err);}
  const int n = params_.horizon_steps;
  const double h = params_.step;
  // z = [jerks (3 per step), deviation, speed and acceleration slacks]: one slack per group
  // for the whole horizon (the largest violation), which keeps the QP small.
  const int nz = 3 * n + 3;
  const SX z = SX::sym("z", nz);
  const SX x0 = SX::sym("x0", 9);
  const SX ref = SX::sym("ref", 9 * n);
  const SX bnd = SX::sym("bounds", 4);  // max speed, horizontal and vertical accel, deviation
  const auto speed_dirs = directions(16);
  const auto dirs = directions(8);

  SX pos = x0(Slice(0, 3)), vel = x0(Slice(3, 6)), acc = x0(Slice(6, 9));
  SX cost = 0;
  std::vector<SX> g;
  for (int k = 0; k < n; ++k) {
    const SX u = z(Slice(3 * k, 3 * k + 3));
    pos = pos + h * vel + 0.5 * h * h * acc + h * h * h / 6.0 * u;
    vel = vel + h * acc + 0.5 * h * h * u;
    acc = acc + h * u;
    const double w = k == n - 1 ? params_.terminal_weight : 1.0;
    const SX rp = ref(Slice(9 * k, 9 * k + 3));
    const SX rv = ref(Slice(9 * k + 3, 9 * k + 6));
    const SX ra = ref(Slice(9 * k + 6, 9 * k + 9));
    cost += w * (params_.weight_position * sumsqr(pos - rp) +
      params_.weight_velocity * sumsqr(vel - rv) + params_.weight_accel * sumsqr(acc - ra)) +
      params_.weight_jerk * sumsqr(u);
    const SX sd = z(3 * n), sv = z(3 * n + 1), sa = z(3 * n + 2);
    addBall(g, pos - rp, bnd(3), sd, dirs);
    addBall(g, vel, bnd(0), sv, speed_dirs);
    // Horizontal and vertical acceleration have their own limits.
    for (const auto & [c, s] : dirs) {
      const SX proj = c * acc(0) + s * acc(1);
      g.push_back(proj - sa - bnd(1));
      g.push_back(-proj - sa - bnd(1));
    }
    g.push_back(acc(2) - sa - bnd(2));
    g.push_back(-acc(2) - sa - bnd(2));
  }
  {
    const SX sl = z(Slice(3 * n, 3 * n + 3));
    cost += kSlackQuadratic * sumsqr(sl) + kSlackLinear * SX::sum1(sl);
  }
  const SX gv = SX::vertcat(g);
  const SX zero = SX::zeros(nz);
  // Quadratic cost and linear constraints: constant Hessian and Jacobian.
  impl_->h = evalf(hessian(cost, z));
  impl_->a = evalf(jacobian(gv, z));
  const SX grad0 = substitute(gradient(cost, z), z, zero);
  const SX upper = -substitute(gv, z, zero);
  impl_->data = casadi::Function("mpc_data", {x0, ref, bnd}, {grad0, upper});
  impl_->nz = nz;
  impl_->ng = static_cast<int>(gv.size1());

  casadi::Dict opts;
  opts["error_on_fail"] = false;
  if (params_.solver == "qpoases") {
    opts["printLevel"] = "none";
  } else {
    opts["print_iter"] = false;
    opts["print_header"] = false;
    opts["print_info"] = false;
  }
  impl_->opts = opts;
  impl_->plugin = params_.solver;
  impl_->solver = impl_->makeSolver();
  impl_->warm.assign(nz, 0.0);
}

PointMassMpc::~PointMassMpc() = default;

bool PointMassMpc::solve(
  const PointState & x0, const std::vector<PointState> & reference, const MpcBounds & bounds,
  Eigen::Vector3d & jerk, std::vector<PointState> * predicted)
{
  const auto start = std::chrono::steady_clock::now();
  const int n = params_.horizon_steps;
  if (static_cast<int>(reference.size()) != n) {
    throw std::invalid_argument("PointMassMpc::solve: the reference needs horizon_steps states");
  }
  std::vector<double> xv(9), rv(9 * n);
  for (int i = 0; i < 3; ++i) {
    xv[i] = x0.p[i];
    xv[3 + i] = x0.v[i];
    xv[6 + i] = x0.a[i];
  }
  for (int k = 0; k < n; ++k) {
    for (int i = 0; i < 3; ++i) {
      rv[9 * k + i] = reference[k].p[i];
      rv[9 * k + 3 + i] = reference[k].v[i];
      rv[9 * k + 6 + i] = reference[k].a[i];
    }
  }
  const std::vector<double> bv = {
    bounds.max_speed, bounds.max_horizontal_accel, bounds.max_vertical_accel,
    bounds.max_deviation};

  bool ok = false;
  try {
    const auto d = impl_->data(std::vector<DM>{DM(xv), DM(rv), DM(bv)});
    std::vector<double> lbx(impl_->nz, 0.0), ubx(impl_->nz, casadi::inf);
    for (int i = 0; i < 3 * n; ++i) {
      lbx[i] = -bounds.max_jerk;
      ubx[i] = bounds.max_jerk;
    }
    casadi::DMDict arg{
      {"h", impl_->h}, {"g", d[0]}, {"a", impl_->a},
      {"lba", DM(std::vector<double>(impl_->ng, -casadi::inf))}, {"uba", d[1]},
      {"lbx", DM(lbx)}, {"ubx", DM(ubx)}, {"x0", DM(impl_->warm)}};
    auto attempt = [&]() {
        const auto res = impl_->solver(arg);
        if (!impl_->solver.stats().at("success").as_bool()) {return false;}
        const std::vector<double> sol = res.at("x").nonzeros();
        for (double v : sol) {
          if (!std::isfinite(v)) {return false;}
        }
        impl_->warm = sol;
        return true;
      };
    ok = attempt();
    if (!ok) {
      // qpOASES hot-starts from the last problem it solved; after a failure (a degenerate
      // active set: "abnormal termination due to TQ factorisation") it refuses every later
      // problem. A new solver, started cold, solves this one.
      ++restarts_;
      impl_->solver = impl_->makeSolver();
      arg["x0"] = DM(std::vector<double>(impl_->nz, 0.0));
      ok = attempt();
    }
  } catch (const std::exception &) {
    ok = false;
  }
  if (ok) {
    const auto & u = impl_->warm;
    jerk = Eigen::Vector3d(u[0], u[1], u[2]);
    if (predicted) {
      predicted->clear();
      PointState x = x0;
      for (int k = 0; k < n; ++k) {
        x = integrate(x, Eigen::Vector3d(u[3 * k], u[3 * k + 1], u[3 * k + 2]), params_.step);
        predicted->push_back(x);
      }
    }
  } else {
    impl_->warm.assign(impl_->nz, 0.0);
  }
  last_solve_s_ =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return ok;
}

}  // namespace uav_controllers
