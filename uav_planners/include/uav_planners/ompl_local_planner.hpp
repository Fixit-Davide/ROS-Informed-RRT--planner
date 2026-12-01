// Local planner plugin: an OMPL asymptotically optimal planner (.planner: AIT* or ABIT*; RRT*
// for the "balanced" objective) inside the window the planner server gives it, against the
// box of the CollisionWorld.
#ifndef UAV_PLANNERS__OMPL_LOCAL_PLANNER_HPP_
#define UAV_PLANNERS__OMPL_LOCAL_PLANNER_HPP_

#include <string>
#include <vector>

#include <rclcpp/logger.hpp>

#include "uav_nav_core/local_planner.hpp"

namespace uav_planners
{

class OmplLocalPlanner : public uav_nav_core::LocalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) override;
  std::vector<Eigen::Vector3d> plan(
    const std::shared_ptr<const uav_nav_core::CollisionWorld> & world,
    const uav_nav_core::Bounds & window, const Eigen::Vector3d & start,
    const Eigen::Vector3d & goal, double solve_time,
    const std::function<bool()> & cancelled) override;

private:
  double range_{4.0}, cost_threshold_{10.0}, length_weight_{10.0}, clearance_weight_{1.0};
  double check_resolution_{0.1}, goal_tolerance_{0.3};
  double climb_weight_{0.0}, descent_weight_{0.0};  // [per m] on top of the length
  bool k_nearest_{false};
  std::string simplify_{"shortcut"};  // .simplify: shortcut, bspline or none
  double shortcut_clearance_{0.3};    // [m] .shortcut_clearance: extra clearance of a cut
  std::string objective_{"path_length_cost_to_go"};
  std::string planner_{"ait_star"};  // .planner: ait_star or abit_star
  int batch_size_{100};               // .batch_size: samples per batch
  rclcpp::Logger logger_{rclcpp::get_logger("OmplLocalPlanner")};
};

}  // namespace uav_planners

#endif  // UAV_PLANNERS__OMPL_LOCAL_PLANNER_HPP_
