#include "uav_planners/ompl_local_planner.hpp"

#include "uav_nav_core/polyline.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/OptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/datastructures/NearestNeighborsSqrtApprox.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/geometric/planners/informedtrees/ABITstar.h>
#include <ompl/geometric/planners/informedtrees/AITstar.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/util/Console.h>
#include <rclcpp/rclcpp.hpp>

namespace ob = ompl::base;
namespace og = ompl::geometric;

namespace uav_planners
{

namespace
{

Eigen::Vector3d toVec(const ob::State * s)
{
  const auto * rv = s->as<ob::RealVectorStateSpace::StateType>();
  return {rv->values[0], rv->values[1], rv->values[2]};
}

template<typename T>
T declareOrGet(rclcpp_lifecycle::LifecycleNode & node, const std::string & name, const T & def)
{
  if (!node.has_parameter(name)) {node.declare_parameter<T>(name, def);}
  return node.get_parameter(name).get_value<T>();
}

// Penalises states close to obstacles: cost = 1 / (clearance + eps), integrated along the path.
// Path length plus a weight per metre climbed and descended. Its cost is never below the
// length, so the length's cost-to-go heuristic and informed sampler stay admissible: the
// ellipsoid of states that could shorten the path contains every state that could lower
// this cost.
class ClimbWeightedLength : public ob::PathLengthOptimizationObjective
{
public:
  ClimbWeightedLength(const ob::SpaceInformationPtr & si, double up, double down)
  : ob::PathLengthOptimizationObjective(si), up_(up), down_(down) {}

  ob::Cost motionCost(const ob::State * s1, const ob::State * s2) const override
  {
    const double dz = toVec(s2).z() - toVec(s1).z();
    return ob::Cost(si_->distance(s1, s2) + (dz > 0.0 ? up_ * dz : -down_ * dz));
  }

private:
  double up_, down_;
};

class ClearanceObjective : public ob::StateCostIntegralObjective
{
public:
  ClearanceObjective(
    const ob::SpaceInformationPtr & si, std::shared_ptr<const uav_nav_core::CollisionWorld> w)
  : ob::StateCostIntegralObjective(si, true), world_(std::move(w)) {}

  ob::Cost stateCost(const ob::State * s) const override
  {
    return ob::Cost(1.0 / (std::min(world_->clearance(toVec(s)), 10.0) + 0.1));
  }

private:
  std::shared_ptr<const uav_nav_core::CollisionWorld> world_;
};

}  // namespace

void OmplLocalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name)
{
  auto node = parent.lock();
  if (!node) {throw std::runtime_error("OmplLocalPlanner: the parent node is gone");}
  logger_ = node->get_logger().get_child(name);
  range_ = declareOrGet<double>(*node, name + ".range", 4.0);
  k_nearest_ = declareOrGet<bool>(*node, name + ".k_nearest", false);
  objective_ = declareOrGet<std::string>(*node, name + ".objective", "path_length_cost_to_go");
  cost_threshold_ = declareOrGet<double>(*node, name + ".cost_threshold", 10.0);
  length_weight_ = declareOrGet<double>(*node, name + ".length_weight", 10.0);
  clearance_weight_ = declareOrGet<double>(*node, name + ".clearance_weight", 1.0);
  climb_weight_ = declareOrGet<double>(*node, name + ".climb_weight", 0.0);
  descent_weight_ = declareOrGet<double>(*node, name + ".descent_weight", 0.0);
  if (!(climb_weight_ >= 0.0) || !(descent_weight_ >= 0.0)) {
    throw std::invalid_argument(name + ".climb_weight and .descent_weight must be >= 0");
  }
  check_resolution_ = declareOrGet<double>(*node, name + ".collision_check_resolution", 0.1);
  goal_tolerance_ = declareOrGet<double>(*node, name + ".goal_tolerance", 0.3);
  simplify_ = declareOrGet<std::string>(*node, name + ".simplify", "shortcut");
  if (simplify_ != "shortcut" && simplify_ != "bspline" && simplify_ != "none") {
    throw std::invalid_argument(
      "unknown " + name + ".simplify '" + simplify_ + "' (shortcut, bspline or none)");
  }
  shortcut_clearance_ = declareOrGet<double>(*node, name + ".shortcut_clearance", 0.3);
  if (!(shortcut_clearance_ >= 0.0)) {
    throw std::invalid_argument(name + ".shortcut_clearance must be >= 0");
  }
  if (objective_ != "path_length" && objective_ != "path_length_cost_to_go" &&
    objective_ != "threshold" && objective_ != "balanced")
  {
    throw std::invalid_argument("unknown " + name + ".objective '" + objective_ + "'");
  }
  planner_ = declareOrGet<std::string>(*node, name + ".planner", "ait_star");
  if (planner_ != "abit_star" && planner_ != "ait_star") {
    throw std::invalid_argument(
      "unknown " + name + ".planner '" + planner_ + "' (abit_star or ait_star)");
  }
  batch_size_ = declareOrGet<int>(*node, name + ".batch_size", 100);
  if (batch_size_ < 1) {throw std::invalid_argument(name + ".batch_size must be >= 1");}
  ompl::msg::setLogLevel(ompl::msg::LOG_WARN);
  RCLCPP_INFO(
    logger_, "%s, objective %s, %d samples per batch",
    objective_ == "balanced" ? "RRT*" : planner_ == "abit_star" ? "ABIT*" : "AIT*",
    objective_.c_str(), batch_size_);
}

std::vector<Eigen::Vector3d> OmplLocalPlanner::plan(
  const std::shared_ptr<const uav_nav_core::CollisionWorld> & w,
  const uav_nav_core::Bounds & window, const Eigen::Vector3d & start_pos,
  const Eigen::Vector3d & goal_pos, double solve_time, const std::function<bool()> & cancelled)
{
  const Eigen::Vector3d & lo = window.min, & hi = window.max;
  auto space = std::make_shared<ob::RealVectorStateSpace>(3);
  ob::RealVectorBounds bounds(3);
  for (int i = 0; i < 3; ++i) {
    bounds.setLow(i, lo[i]);
    bounds.setHigh(i, hi[i]);
  }
  space->setBounds(bounds);

  auto si = std::make_shared<ob::SpaceInformation>(space);
  // NaN fails no bounds comparison, so satisfiesBounds() accepts it: count such states.
  auto non_finite = std::make_shared<std::atomic<size_t>>(0);
  si->setStateValidityChecker(
    [w, si_raw = si.get(), non_finite](const ob::State * s) {
      const Eigen::Vector3d p = toVec(s);
      if (!p.allFinite()) {++*non_finite; return false;}
      return si_raw->satisfiesBounds(s) && w->isFree(p);
    });
  // Half the resolution the path is checked at downstream: OMPL samples a motion at other
  // points than CollisionWorld::isSegmentFree does, and a long edge (ABIT* and AIT* have no
  // range limit) can graze a voxel corner between one set of samples and not the other. The
  // controller checks the robot box, planning_margin smaller per side, so a graze of the
  // planning box is not a collision there.
  si->setStateValidityCheckingResolution(0.5 * check_resolution_ / space->getMaximumExtent());
  si->setup();

  ob::ScopedState<ob::RealVectorStateSpace> start(space), goal(space);
  for (int i = 0; i < 3; ++i) {
    start[i] = std::clamp(start_pos[i], lo[i], hi[i]);
    goal[i] = std::clamp(goal_pos[i], lo[i], hi[i]);
  }

  auto pdef = std::make_shared<ob::ProblemDefinition>(si);
  pdef->setStartAndGoalStates(start, goal, goal_tolerance_);
  // Start may lie inside an inflated voxel (e.g. close to a wall): nudge it out.
  pdef->fixInvalidInputStates(1.2, 1.2, 100);

  ob::OptimizationObjectivePtr obj;
  bool informed = true;
  const auto length = [&]() -> ob::OptimizationObjectivePtr {
      if (climb_weight_ > 0.0 || descent_weight_ > 0.0) {
        return std::make_shared<ClimbWeightedLength>(si, climb_weight_, descent_weight_);
      }
      return std::make_shared<ob::PathLengthOptimizationObjective>(si);
    };
  if (objective_ == "path_length") {
    obj = length();
  } else if (objective_ == "path_length_cost_to_go") {
    obj = length();
    obj->setCostToGoHeuristic(&ob::goalRegionCostToGo);
  } else if (objective_ == "threshold") {
    obj = length();
    obj->setCostThreshold(ob::Cost(cost_threshold_));
  } else {  // balanced
    auto multi = std::make_shared<ob::MultiOptimizationObjective>(si);
    multi->addObjective(length(), length_weight_);
    multi->addObjective(std::make_shared<ClearanceObjective>(si, w), clearance_weight_);
    obj = multi;
    informed = false;  // informed sampling is only defined for path length objectives
  }
  pdef->setOptimizationObjective(obj);

  ob::PlannerPtr planner;
  if (informed && planner_ == "ait_star") {
    // AIT*: a reverse search from the goal over the same samples gives every forward edge an
    // obstacle-aware heuristic, so the first path comes early even in clutter.
    auto p = std::make_shared<og::AITstar>(si);
    p->setBatchSize(static_cast<unsigned>(batch_size_));
    planner = p;
  } else if (informed) {
    // ABIT*: batches of informed samples searched in order of their cost (BIT*), with an
    // inflated heuristic for a quick first path that is then improved.
    auto p = std::make_shared<og::ABITstar>(si);
    p->setSamplesPerBatch(static_cast<unsigned>(batch_size_));
    planner = p;
  } else {
    // The clearance objective has no admissible length heuristic: plain RRT*.
    auto p = std::make_shared<og::RRTstar>(si);
    p->setRange(range_);
    p->setKNearest(k_nearest_);
    // OMPL 1.6's default NearestNeighborsGNAT returns duplicate motions from list() after
    // the start state is moved by fixInvalidInputStates(); RRTstar::freeMemory then frees
    // the same motion twice and segfaults. SqrtApprox has no such bug.
    p->setNearestNeighbors<ompl::NearestNeighborsSqrtApprox>();
    planner = p;
  }
  planner->setProblemDefinition(pdef);
  planner->setup();

  auto ptc = ob::plannerOrTerminationCondition(
    ob::timedPlannerTerminationCondition(solve_time),
    ob::PlannerTerminationCondition([&cancelled]() {return cancelled && cancelled();}));

  const auto t0 = std::chrono::steady_clock::now();
  const ob::PlannerStatus status = planner->solve(ptc);
  if (*non_finite > 0) {
    RCLCPP_WARN(logger_, "OMPL produced %zu non-finite states (rejected)", non_finite->load());
  }
  if (status != ob::PlannerStatus::EXACT_SOLUTION) {
    RCLCPP_WARN(
      logger_, "Planner status: %s (start %s, goal %s, window [%.1f %.1f %.1f]-[%.1f %.1f %.1f])",
      status.asString().c_str(), w->isFree(start_pos) ? "free" : "in collision",
      w->isFree(goal_pos) ? "free" : "in collision", lo.x(), lo.y(), lo.z(), hi.x(), hi.y(), hi.z());
    return {};
  }

  auto path = *pdef->getSolutionPath()->as<og::PathGeometric>();
  if (simplify_ == "bspline") {
    og::PathSimplifier simplifier(si);
    og::PathGeometric smoothed = path;
    simplifier.reduceVertices(smoothed);
    simplifier.smoothBSpline(smoothed, 2);
    if (smoothed.check()) {path = smoothed;}
  }
  std::vector<Eigen::Vector3d> out;
  for (std::size_t i = 0; i < path.getStateCount(); ++i) {out.push_back(toVec(path.getState(i)));}
  const double raw_length = uav_nav_core::polylineLength(out);
  if (simplify_ == "shortcut" && objective_ != "balanced") {
    // The tree's vertices are random: from each kept point straight to the farthest one in
    // sight (over the path cut every kShortcutSpacing, so the cuts can land between
    // vertices). Fewer, straighter legs: fewer turns to slow down and yaw for. A cut must
    // clear obstacles by shortcut_clearance more than the planning box: cuts that graze a
    // wall were blocked again by every new voxel on its face (a maze took 50 blocked paths
    // instead of 32). Where no cut is that clear the tree's own path stays. Not with the
    // clearance objective, whose detours away from obstacles are wanted.
    constexpr double kShortcutSpacing = 0.5;  // [m]
    const uav_nav_core::CollisionWorld clear(
      w->map(), w->boxSize() + Eigen::Vector3d::Constant(2.0 * shortcut_clearance_), w->obstacles());
    out = uav_nav_core::shortcut(clear, uav_nav_core::densify(out, kShortcutSpacing), check_resolution_);
  }
  RCLCPP_INFO(
    logger_, "Found local path: %zu vertices, %.2f m (%.2f m from the tree), %.0f ms", out.size(),
    uav_nav_core::polylineLength(out), raw_length,
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  return out;
}

}  // namespace uav_planners

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(uav_planners::OmplLocalPlanner, uav_nav_core::LocalPlanner)
