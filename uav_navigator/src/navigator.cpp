#include "uav_navigator/navigator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <behaviortree_cpp/utils/shared_library.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/create_timer_ros.hpp>

namespace uav_navigator
{

namespace
{

Eigen::Vector3d toVec(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 3) {throw std::invalid_argument(name + " must have 3 elements");}
  return {v[0], v[1], v[2]};
}

constexpr uint16_t kNavUnknown = nav2_msgs::action::NavigateToPose::Result::UNKNOWN;
constexpr uint16_t kNavTfError = nav2_msgs::action::NavigateToPose::Result::TF_ERROR;

}  // namespace

Navigator::Navigator(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("navigator", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::vector<double>>("bounds.min", {-20.0, -20.0, 0.5});
  declare_parameter<std::vector<double>>("bounds.max", {20.0, 20.0, 4.0});
  declare_parameter<double>("bounds.ceiling", 0.0);  // 0: bounds.max z
  declare_parameter<double>("default_goal_altitude", 2.0);
  declare_parameter<double>("clicked_point_offset", 1.0);
  declare_parameter<std::string>("topics.goal", "/goal_pose");
  declare_parameter<std::string>("topics.clicked_point", "/clicked_point");  // "" : off
  declare_parameter<std::string>("topics.controller_state", "/controller_server/state");
  // Empty: behavior_trees/navigate_with_recovery.xml of this package.
  declare_parameter<std::string>("bt.xml_file", "");
  declare_parameter<std::vector<std::string>>(
    "bt.plugin_libs", {"uav_navigator_bt_nodes", "nav2_pipeline_sequence_bt_node",
      "nav2_recovery_node_bt_node", "nav2_rate_controller_bt_node",
      "nav2_round_robin_node_bt_node"});
  // Runtime: the height of goals without one (RViz 2D goal).
  param_check_ = add_on_set_parameters_callback(
    [](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult r;
      r.successful = true;
      for (const auto & p : params) {
        if ((p.get_name() == "default_goal_altitude" || p.get_name() == "clicked_point_offset") &&
          !std::isfinite(p.as_double()))
        {
          r.successful = false;
          r.reason = p.get_name() + " must be finite";
        }
      }
      return r;
    });
  param_cb_ = add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      for (const auto & p : params) {
        if (p.get_name() == "default_goal_altitude") {
          default_goal_altitude_ = p.as_double();
          RCLCPP_INFO(get_logger(), "Goals without a height now fly at %.1f m", default_goal_altitude_);
        } else if (p.get_name() == "clicked_point_offset") {
          clicked_offset_ = p.as_double();
        }
      }
    });
  declare_parameter<double>("bt.loop_rate_hz", 20.0);
  declare_parameter<int>("bt.groot_port", 0);  // > 0: live view in Groot2 on this port
  declare_parameter<double>("diagnostics.controller_state_timeout", 2.0);
}

Navigator::~Navigator() = default;

// ============================================================================
// Lifecycle
// ============================================================================

Navigator::CallbackReturn Navigator::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    bounds_min_ = toVec(get_parameter("bounds.min").as_double_array(), "bounds.min");
    bounds_max_ = toVec(get_parameter("bounds.max").as_double_array(), "bounds.max");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  map_frame_ = get_parameter("map_frame").as_string();
  default_goal_altitude_ = get_parameter("default_goal_altitude").as_double();
  clicked_offset_ = get_parameter("clicked_point_offset").as_double();
  ceiling_ = std::max(bounds_max_.z(), get_parameter("bounds.ceiling").as_double());
  goal_topic_ = get_parameter("topics.goal").as_string();
  clicked_topic_ = get_parameter("topics.clicked_point").as_string();
  controller_state_topic_ = get_parameter("topics.controller_state").as_string();
  bt_xml_file_ = get_parameter("bt.xml_file").as_string();
  bt_plugin_libs_ = get_parameter("bt.plugin_libs").as_string_array();
  loop_rate_ = get_parameter("bt.loop_rate_hz").as_double();
  groot_port_ = static_cast<int>(get_parameter("bt.groot_port").as_int());
  state_timeout_ = get_parameter("diagnostics.controller_state_timeout").as_double();
  if (!(loop_rate_ > 0.0)) {
    RCLCPP_ERROR(get_logger(), "bt.loop_rate_hz must be > 0");
    return CallbackReturn::FAILURE;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_buffer_->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // The tree is built once: its nodes create their action and service clients here, so
  // they are discovered long before the first goal.
  try {
    if (bt_xml_file_.empty()) {
      bt_xml_file_ = (ament_index_cpp::get_package_share_path("uav_navigator") /
        "behavior_trees" / "navigate_with_recovery.xml").string();
    }
    factory_ = std::make_unique<BT::BehaviorTreeFactory>();
    for (const auto & lib : bt_plugin_libs_) {
      factory_->registerFromPlugin(BT::SharedLibrary::getOSName(lib));
    }
    blackboard_ = BT::Blackboard::create();
    blackboard_->set<rclcpp_lifecycle::LifecycleNode::WeakPtr>("node", shared_from_this());
    blackboard_->set<uint64_t>("goal_id", 0);
    blackboard_->set<int>("replans", 0);
    blackboard_->set<double>("max_altitude", 0.0);
    blackboard_->set<std::string>("error_msg", "");
    blackboard_->set<std::string>("abort_navigation", "");
    tree_ = std::make_unique<BT::Tree>(factory_->createTreeFromFile(bt_xml_file_, blackboard_));
    if (groot_port_ > 0) {
      groot_ = std::make_unique<BT::Groot2Publisher>(*tree_, static_cast<unsigned>(groot_port_));
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Cannot build the behavior tree '%s': %s", bt_xml_file_.c_str(), e.what());
    groot_.reset();
    tree_.reset();
    blackboard_.reset();
    factory_.reset();
    return CallbackReturn::FAILURE;
  }

  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("none");
  diagnostics_->add("navigator", this, &Navigator::diagnose);
  const std::string groot =
    groot_port_ > 0 ? ", Groot2 on port " + std::to_string(groot_port_) : std::string();
  RCLCPP_INFO(
    get_logger(), "Configured: behavior tree %s, ticked at %.0f Hz%s", bt_xml_file_.c_str(),
    loop_rate_, groot.c_str());
  return CallbackReturn::SUCCESS;
}

Navigator::CallbackReturn Navigator::on_activate(const rclcpp_lifecycle::State &)
{
  state_sub_ = create_subscription<ControllerState>(
    controller_state_topic_, rclcpp::QoS(1).transient_local(),
    [this](ControllerState::SharedPtr m) {
      controller_state_ = *m;
      last_state_time_ = now();
      blackboard_->set<ControllerState>("controller_state", *m);
    });
  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    goal_topic_, rclcpp::QoS(1),
    [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {goalTopicCallback(m);});
  if (!clicked_topic_.empty()) {
    clicked_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      clicked_topic_, rclcpp::QoS(1),
      [this](geometry_msgs::msg::PointStamped::SharedPtr m) {clickedPointCallback(m);});
  }
  nav_server_ = rclcpp_action::create_server<NavigateToPose>(
    this, "navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<NavGoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<NavGoalHandle> gh) {acceptNavigation(gh);});
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / loop_rate_), [this]() {tick();});
  return CallbackReturn::SUCCESS;
}

Navigator::CallbackReturn Navigator::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (navigating_) {
    stopNavigation("navigator deactivated");
    finishNavigation(false, kNavUnknown, "navigator deactivated");
  }
  timer_.reset();
  nav_server_.reset();
  goal_sub_.reset();
  clicked_sub_.reset();
  state_sub_.reset();
  controller_state_.reset();
  last_state_time_.reset();
  return CallbackReturn::SUCCESS;
}

Navigator::CallbackReturn Navigator::on_cleanup(const rclcpp_lifecycle::State &)
{
  diagnostics_.reset();
  groot_.reset();
  tree_.reset();
  blackboard_.reset();
  factory_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  return CallbackReturn::SUCCESS;
}

Navigator::CallbackReturn Navigator::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (navigating_ && tree_) {tree_->haltTree();}
  navigating_ = false;
  timer_.reset();
  nav_server_.reset();
  groot_.reset();
  tree_.reset();
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// Goals
// ============================================================================

std::optional<Eigen::Vector3d> Navigator::toMapGoal(const geometry_msgs::msg::PoseStamped & pose)
{
  geometry_msgs::msg::PoseStamped goal = pose;
  if (!goal.header.frame_id.empty() && goal.header.frame_id != map_frame_) {
    try {
      goal = tf_buffer_->transform(goal, map_frame_, tf2::durationFromSec(0.2));
    } catch (const tf2::TransformException & e) {
      RCLCPP_ERROR(get_logger(), "Cannot transform goal into '%s': %s", map_frame_.c_str(), e.what());
      return std::nullopt;
    }
  }
  Eigen::Vector3d g(goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
  if (!g.allFinite()) {return std::nullopt;}
  // RViz "2D Goal Pose" has z = 0: replace it with the configured altitude.
  if (g.z() < bounds_min_.z()) {g.z() = default_goal_altitude_;}
  Eigen::Vector3d top = bounds_max_;
  top.z() = ceiling_;  // above bounds.max z, the plans of this goal use the higher volume
  return g.cwiseMax(bounds_min_).cwiseMin(top);
}

void Navigator::clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  // RViz "Publish Point": a point on what was clicked (a map voxel, the ground).
  geometry_msgs::msg::PoseStamped pose;
  pose.header = msg->header;
  pose.pose.position = msg->point;
  pose.pose.position.z += clicked_offset_;
  pose.pose.orientation.w = 1.0;
  const auto g = toMapGoal(pose);
  if (!g) {return;}
  if (nav_goal_) {finishNavigation(false, kNavUnknown, "replaced by a goal on " + clicked_topic_);}
  startNavigation(*g);
}

void Navigator::goalTopicCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  const auto g = toMapGoal(*msg);
  if (!g) {return;}
  if (nav_goal_) {finishNavigation(false, kNavUnknown, "replaced by a goal on " + goal_topic_);}
  startNavigation(*g);
}

void Navigator::acceptNavigation(const std::shared_ptr<NavGoalHandle> & gh)
{
  const auto g = toMapGoal(gh->get_goal()->pose);
  if (!g) {
    auto r = std::make_shared<NavigateToPose::Result>();
    r->error_code = kNavTfError;
    r->error_msg = "goal cannot be expressed in " + map_frame_;
    gh->abort(r);
    return;
  }
  if (nav_goal_) {finishNavigation(false, kNavUnknown, "replaced by a newer goal");}
  nav_goal_ = gh;
  startNavigation(*g);
}

void Navigator::startNavigation(const Eigen::Vector3d & g)
{
  goal_ = g;
  ++goal_id_;
  nav_start_ = now();
  geometry_msgs::msg::Point p;
  p.x = g.x();
  p.y = g.y();
  p.z = g.z();
  blackboard_->set<geometry_msgs::msg::Point>("goal", p);
  blackboard_->set<uint64_t>("goal_id", goal_id_);
  blackboard_->set<int>("replans", 0);
  // A goal above the usual volume raises its top to the goal; recoveries may raise it more.
  blackboard_->set<double>("max_altitude", g.z() > bounds_max_.z() ? g.z() : 0.0);
  blackboard_->set<std::string>("abort_navigation", "");
  RCLCPP_INFO(get_logger(), "New goal: [%.2f, %.2f, %.2f]", g.x(), g.y(), g.z());
  if (!navigating_) {
    // Otherwise the running tree sees the new goal_id and switches to it, keeping the
    // vehicle on its current path until the new one is ready.
    navigating_ = true;
    blackboard_->set<std::string>("error_msg", "");
    tickTree();
  }
}

void Navigator::stopNavigation(const std::string & why)
{
  if (navigating_ && tree_) {
    RCLCPP_INFO(get_logger(), "%s: stopping", why.c_str());
    tree_->haltTree();
  }
  navigating_ = false;
}

void Navigator::finishNavigation(bool success, uint16_t code, const std::string & msg)
{
  last_result_ = success ? "succeeded" : msg;
  goal_.reset();
  if (!nav_goal_) {return;}
  const auto gh = std::move(nav_goal_);
  nav_goal_.reset();
  if (!gh->is_active()) {return;}
  auto r = std::make_shared<NavigateToPose::Result>();
  r->error_code = success ? NavigateToPose::Result::NONE : code;
  r->error_msg = msg;
  if (success) {
    gh->succeed(r);
  } else if (gh->is_canceling()) {
    gh->canceled(r);
  } else {
    gh->abort(r);
  }
}

// ============================================================================
// Tree
// ============================================================================

void Navigator::tickTree()
{
  if (!navigating_ || !tree_) {return;}
  BT::NodeStatus status;
  try {
    status = tree_->tickOnce();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Behavior tree error: %s", e.what());
    stopNavigation("behavior tree error");
    finishNavigation(false, kNavUnknown, std::string("behavior tree error: ") + e.what());
    return;
  }
  // The pilot or PX4's failsafe took over (FollowPath saw it): no recovery, end it now.
  const std::string taken_over = blackboard_->get<std::string>("abort_navigation");
  if (!taken_over.empty()) {
    blackboard_->set<std::string>("abort_navigation", "");
    RCLCPP_WARN(get_logger(), "Navigation aborted: %s", taken_over.c_str());
    stopNavigation("vehicle taken over");
    finishNavigation(false, kNavUnknown, taken_over);
    return;
  }
  if (status == BT::NodeStatus::SUCCESS) {
    navigating_ = false;
    finishNavigation(true, 0, "");
  } else if (status == BT::NodeStatus::FAILURE) {
    navigating_ = false;
    const std::string why = blackboard_->get<std::string>("error_msg");
    RCLCPP_WARN(get_logger(), "Navigation aborted: %s", why.empty() ? "tree failed" : why.c_str());
    finishNavigation(false, kNavUnknown, why);
  }
}

void Navigator::tick()
{
  if (nav_goal_ && nav_goal_->is_canceling()) {
    stopNavigation("Navigation canceled");
    finishNavigation(false, kNavUnknown, "canceled");
    return;
  }
  tickTree();
  if (nav_goal_ && nav_goal_->is_executing() && goal_) {
    auto fb = std::make_shared<NavigateToPose::Feedback>();
    fb->current_pose.header.frame_id = map_frame_;
    fb->current_pose.header.stamp = now();
    fb->current_pose.pose.orientation.w = 1.0;
    if (controller_state_) {
      fb->current_pose.pose.position = controller_state_->position;
      const auto & p = controller_state_->position;
      fb->distance_remaining = static_cast<float>(
        (Eigen::Vector3d(p.x, p.y, p.z) - *goal_).norm());
    }
    fb->navigation_time = rclcpp::Duration(now() - nav_start_);
    fb->number_of_recoveries = static_cast<int16_t>(blackboard_->get<int>("replans"));
    nav_goal_->publish_feedback(fb);
  }
}

void Navigator::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const bool active = get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  const double state_age = last_state_time_ ? (now() - *last_state_time_).seconds() : -1.0;
  if (!active) {
    stat.summary(DiagnosticStatus::WARN, "inactive");
  } else if (!last_state_time_) {
    stat.summary(DiagnosticStatus::WARN, "no controller state on " + controller_state_topic_);
  } else if (state_age > state_timeout_) {
    stat.summaryf(DiagnosticStatus::WARN, "controller state is %.1f s old", state_age);
  } else {
    stat.summary(DiagnosticStatus::OK, navigating_ ? "navigating" : "idle");
  }
  stat.add("behavior tree", bt_xml_file_);
  stat.add("navigating", navigating_ ? "true" : "false");
  if (goal_) {stat.addf("goal", "%.2f %.2f %.2f", goal_->x(), goal_->y(), goal_->z());}
  if (navigating_) {
    stat.addf("navigation time [s]", "%.1f", (now() - nav_start_).seconds());
    stat.addf("replans", "%d", blackboard_->get<int>("replans"));
  }
  stat.addf("controller state age [s]", "%.2f", state_age);
  if (!last_result_.empty()) {stat.add("last navigation", last_result_);}
}

}  // namespace uav_navigator

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_navigator::Navigator)
