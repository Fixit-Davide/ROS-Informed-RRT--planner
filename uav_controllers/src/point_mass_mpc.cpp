#include "uav_controllers/point_mass_mpc.hpp"

#include <array>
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

constexpr double kGravity = 9.81;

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

// `n` horizontal unit directions around the circle.
std::vector<std::pair<double, double>> ring(int n)
{
  std::vector<std::pair<double, double>> d;
  for (int i = 0; i < n; ++i) {
    const double t = 2.0 * M_PI * i / n;
    d.emplace_back(std::cos(t), std::sin(t));
  }
  return d;
}

// One step of `h` s at constant jerk u: c ramps, a follows c with time constant tau (exact
// solution of a' = (c - a) / tau), v and p integrate a. For Eigen vectors and CasADi SX.
template<typename V>
void advance(V & p, V & v, V & a, V & c, const V & u, double h, double tau)
{
  const double e = tau > 0.0 ? std::exp(-h / tau) : 0.0;
  // a - (c - tau u) decays as e^(-t/tau): how far a is from following the ramp of c.
  const V k = a - c + tau * u;
  p = p + h * v + 0.5 * h * h * c + h * h * h / 6.0 * u - 0.5 * tau * h * h * u +
    tau * (h - tau * (1.0 - e)) * k;
  v = v + h * c + 0.5 * h * h * u - tau * h * u + tau * (1.0 - e) * k;
  c = c + h * u;
  a = c - tau * u + e * k;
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
    !(p.max_jerk > 0.0))
  {
    return "max_deviation and max_jerk must be > 0, max_tilt in (0, 1.2)";
  }
  if (!(p.accel_lag >= 0.0) || !(p.accel_lag <= 1.0) || !(p.drag >= 0.0) || !(p.drag <= 2.0)) {
    return "accel_lag must be in [0, 1] s, drag in [0, 2] 1/s";
  }
  if (p.max_iterations < 0) {return "max_iterations must be >= 0 (0: the solver's own)";}
  return {};
}

PointState integrate(const PointState & x, const Eigen::Vector3d & jerk, double dt, double lag)
{
  PointState n = x;
  advance<Eigen::Vector3d>(n.p, n.v, n.a, n.c, jerk, dt, lag);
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
  const double tau = params_.accel_lag;
  const double drag = params_.drag;
  const double tan_tilt = std::tan(params_.max_tilt);
  // z = [jerks (3 per step), deviation, speed and thrust slacks]: one slack per group for the
  // whole horizon (the largest violation), which keeps the QP small.
  const int nz = 3 * n + 3;
  const SX z = SX::sym("z", nz);
  const SX x0 = SX::sym("x0", 12);  // p, v, a, c
  const SX ref = SX::sym("ref", 9 * n);
  const SX bnd = SX::sym("bounds", 4);  // max speed, deviation, max and min thrust / mass
  const auto speed_dirs = directions(16);
  const auto dirs = directions(8);
  const auto around = ring(8);
  // Planes of the thrust ball, over the tilt cone: straight up, and 8 around at half and at
  // the full tilt from vertical.
  std::vector<std::array<double, 3>> thrust_dirs{{0.0, 0.0, 1.0}};
  for (const double polar : {0.5 * params_.max_tilt, params_.max_tilt}) {
    for (const auto & [c, s] : around) {
      thrust_dirs.push_back({std::sin(polar) * c, std::sin(polar) * s, std::cos(polar)});
    }
  }

  SX pos = x0(Slice(0, 3)), vel = x0(Slice(3, 6)), acc = x0(Slice(6, 9)), cmd = x0(Slice(9, 12));
  SX cost = 0;
  std::vector<SX> g;
  const SX sd = z(3 * n), sv = z(3 * n + 1), sa = z(3 * n + 2);
  for (int k = 0; k < n; ++k) {
    const SX u = z(Slice(3 * k, 3 * k + 3));
    advance<SX>(pos, vel, acc, cmd, u, h, tau);
    const double w = k == n - 1 ? params_.terminal_weight : 1.0;
    const SX rp = ref(Slice(9 * k, 9 * k + 3));
    const SX rv = ref(Slice(9 * k + 3, 9 * k + 6));
    const SX ra = ref(Slice(9 * k + 6, 9 * k + 9));
    cost += w * (params_.weight_position * sumsqr(pos - rp) +
      params_.weight_velocity * sumsqr(vel - rv) + params_.weight_accel * sumsqr(acc - ra)) +
      params_.weight_jerk * sumsqr(u);
    addBall(g, pos - rp, bnd(1), sd, dirs);
    addBall(g, vel, bnd(0), sv, speed_dirs);
    // Thrust per unit mass asked of the vehicle: the commanded acceleration, the rotor drag
    // to overcome, gravity.
    const SX fx = cmd(0) + drag * vel(0), fy = cmd(1) + drag * vel(1), fz = cmd(2) + kGravity;
    for (const auto & [c, s] : around) {  // tilt cone
      g.push_back(c * fx + s * fy - tan_tilt * fz - sa);
    }
    for (const auto & d : thrust_dirs) {  // thrust ball
      g.push_back(d[0] * fx + d[1] * fy + d[2] * fz - sa - bnd(2));
    }
    g.push_back(bnd(3) - fz - sa);  // least thrust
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
    // The constraints come in groups that share one slack (and the polygons' sides are
    // near-parallel), so the active set is often degenerate: without the full linear
    // independence tests qpOASES failed ~0.3 % of the solves when braking hard ("abnormal
    // termination due to TQ factorisation"), even started cold; with them, none in 26500,
    // at the same cost.
    opts["enableFullLITests"] = true;
    if (params_.max_iterations > 0) {opts["nWSR"] = params_.max_iterations;}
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
  std::vector<double> xv(12), rv(9 * n);
  for (int i = 0; i < 3; ++i) {
    xv[i] = x0.p[i];
    xv[3 + i] = x0.v[i];
    xv[6 + i] = x0.a[i];
    xv[9 + i] = x0.c[i];
  }
  for (int k = 0; k < n; ++k) {
    for (int i = 0; i < 3; ++i) {
      rv[9 * k + i] = reference[k].p[i];
      rv[9 * k + 3 + i] = reference[k].v[i];
      rv[9 * k + 6 + i] = reference[k].a[i];
    }
  }
  const std::vector<double> bv = {
    bounds.max_speed, bounds.max_deviation, bounds.max_thrust_accel, bounds.min_thrust_accel};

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
    bool stopped = false;
    auto attempt = [&]() {
        const auto res = impl_->solver(arg);
        const auto stats = impl_->solver.stats();
        if (!stats.at("success").as_bool()) {
          const auto st = stats.find("unified_return_status");
          stopped = st != stats.end() && st->second.is_string() &&
            st->second.as_string() == "SOLVER_RET_LIMITED";
          return false;
        }
        const std::vector<double> sol = res.at("x").nonzeros();
        for (double v : sol) {
          if (!std::isfinite(v)) {return false;}
        }
        impl_->warm = sol;
        return true;
      };
    ok = attempt();
    if (!ok && stopped) {
      // Out of iterations: no time for another try. The solver keeps its working set and
      // goes on from it on the next solve.
      ++limited_;
    } else if (!ok) {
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
        x = integrate(
          x, Eigen::Vector3d(u[3 * k], u[3 * k + 1], u[3 * k + 2]), params_.step,
          params_.accel_lag);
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
