#include "uav_navigator/bt_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <behaviortree_cpp/bt_factory.h>

namespace uav_navigator
{

namespace
{

using ControllerState = uav_nav_msgs::msg::ControllerState;

rclcpp_lifecycle::LifecycleNode::SharedPtr lockNode(const BT::NodeConfig & config)
{
  auto weak = config.blackboard->get<rclcpp_lifecycle::LifecycleNode::WeakPtr>("node");
  auto node = weak.lock();
  if (!node) {throw BT::RuntimeError("the navigator node is gone");}
  return node;
}

// Input port value, or `def` when the port or its blackboard entry is not set (yet).
template<typename T>
T input(const BT::TreeNode & n, const std::string & port, const T & def)
{
  const auto v = n.getInput<T>(port);
  return v ? v.value() : def;
}

void setError(const BT::NodeConfig & config, const std::string & why)
{
  config.blackboard->rootBlackboard()->set<std::string>("error_msg", why);
}

}  // namespace

// ============================================================================
// WaitForAirborne
// ============================================================================

WaitForAirborne::WaitForAirborne(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), logger_(lockNode(config)->get_logger())
{}

BT::PortsList WaitForAirborne::providedPorts()
{
  return {BT::InputPort<ControllerState>("controller_state", "latest controller state")};
}

bool WaitForAirborne::airborne()
{
  const auto s = getInput<ControllerState>("controller_state");
  return s && (s->state == ControllerState::HOVER || s->state == ControllerState::FOLLOW_PATH);
}

BT::NodeStatus WaitForAirborne::onStart()
{
  if (airborne()) {return BT::NodeStatus::SUCCESS;}
  RCLCPP_INFO(
    logger_, "Waiting for the controller to fly the vehicle (its takeoff, or its PX4 mode "
    "taking over in the air): planning starts then");
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitForAirborne::onRunning()
{
  return airborne() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

// ============================================================================
// PlanSegment
// ============================================================================

PlanSegment::PlanSegment(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), logger_(rclcpp::get_logger("navigator"))
{
  auto node = lockNode(config);
  logger_ = node->get_logger();
  map_frame_ = node->get_parameter("map_frame").as_string();
  plan_client_ = rclcpp_action::create_client<ComputePath>(
    node, input<std::string>(*this, "compute_path_action", "compute_path"));
  start_client_ = node->create_client<GetReplanStart>(
    input<std::string>(*this, "replan_start_service", "/controller_server/get_replan_start"));
}

BT::PortsList PlanSegment::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::Point>("goal", "navigation goal in map_frame"),
    BT::InputPort<uint64_t>("goal_id", "changes with every new goal"),
    BT::InputPort<uint64_t>("segment_id", "path_id of the segment being flown (FollowPath)"),
    BT::InputPort<bool>("segment_final", "that segment ends at the goal"),
    BT::InputPort<double>("distance_remaining", "[m] left on that segment"),
    BT::InputPort<bool>("blocked", "the controller reports that segment blocked"),
    BT::InputPort<double>("solve_time", 0.5, "[s] local planner budget, doubled per failure"),
    BT::InputPort<double>("max_solve_time", 2.0, "[s] the doubling stops here"),
    BT::InputPort<double>(
      "replan_distance", 5.0, "[m] plan the next segment when this much is left"),
    BT::InputPort<bool>("replan_on_block", true, "replan when the path ahead gets blocked"),
    BT::InputPort<int>(
      "max_blocked_replans", 5,
      "this many blocked-path replans within blocked_window: fail (recoveries take over; 0: off)"),
    BT::InputPort<double>("blocked_window", 8.0, "[s] see max_blocked_replans"),
    BT::InputPort<double>(
      "lookahead_margin", 0.2, "[s] added to solve_time for where the plan must start"),
    BT::InputPort<double>(
      "server_timeout", 5.0, "[s] beyond solve_time: give up when no answer comes"),
    BT::InputPort<double>(
      "max_altitude", "[m] top of the planning volume (0 or unset: the planner's bounds.max z)"),
    BT::InputPort<std::string>("compute_path_action", "compute_path", "planner server action"),
    BT::InputPort<std::string>(
      "replan_start_service", "/controller_server/get_replan_start", "controller service"),
    BT::OutputPort<nav_msgs::msg::Path>("path", "the new path"),
    BT::OutputPort<bool>("final", "the new path ends at the goal"),
    BT::OutputPort<uint64_t>("path_id", "id of the new path (increases)"),
    BT::BidirectionalPort<uint64_t>("path_goal_id", "goal_id the newest path belongs to"),
    BT::BidirectionalPort<int>("replans", "blocked-path replans (incremented here)"),
  };
}

double PlanSegment::solveTime() const
{
  const double base = input<double>(*this, "solve_time", 0.5);
  const double cap = std::max(base, input<double>(*this, "max_solve_time", 2.0));
  return std::min(base * std::pow(2.0, failures_), cap);
}

bool PlanSegment::currentSegmentBlocked()
{
  return input<bool>(*this, "replan_on_block", true) && input<bool>(*this, "blocked", false) &&
         input<uint64_t>(*this, "segment_id", 0) == last_path_id_ && last_path_id_ != 0;
}

PlanSegment::Kind PlanSegment::needed()
{
  const uint64_t goal_id = input<uint64_t>(*this, "goal_id", 0);
  if (goal_id == 0) {return Kind::NONE;}
  if (input<uint64_t>(*this, "path_goal_id", 0) != goal_id) {return Kind::NEW_GOAL;}
  // Wait until the newest path is the one being flown: its feedback is what counts.
  if (input<uint64_t>(*this, "segment_id", 0) != last_path_id_) {return Kind::NONE;}
  if (currentSegmentBlocked()) {return Kind::BLOCKED;}
  if (!input<bool>(*this, "segment_final", true) &&
    input<double>(*this, "distance_remaining", 1e9) < input<double>(*this, "replan_distance", 5.0))
  {
    return Kind::NEXT_SEGMENT;
  }
  return Kind::NONE;
}

BT::NodeStatus PlanSegment::onStart()
{
  const Kind k = needed();
  return k == Kind::NONE ? BT::NodeStatus::SUCCESS : start(k);
}

BT::NodeStatus PlanSegment::start(Kind kind)
{
  const uint64_t goal_id = input<uint64_t>(*this, "goal_id", 0);
  const auto goal = getInput<geometry_msgs::msg::Point>("goal");
  if (!goal) {return fail("no goal on the blackboard");}
  if (failures_goal_id_ != goal_id) {
    failures_ = 0;
    failures_goal_id_ = goal_id;
    blocked_times_.clear();
  }
  if (kind == Kind::BLOCKED) {
    // Every new path blocked again at once (something keeps coming into the space the vehicle
    // is in, a turning bar sweeping through it): replanning alone does not get out of that.
    // Fail, so that the recoveries (wait, climb, back up) take over. The times are kept: the
    // retries fail too until the window has passed.
    const auto now = std::chrono::steady_clock::now();
    const auto window = std::chrono::duration<double>(input<double>(*this, "blocked_window", 8.0));
    blocked_times_.push_back(now);
    while (now - blocked_times_.front() > window) {blocked_times_.pop_front();}
    const int max_blocked = input<int>(*this, "max_blocked_replans", 5);
    if (max_blocked > 0 && static_cast<int>(blocked_times_.size()) >= max_blocked) {
      RCLCPP_WARN(
        logger_, "Path blocked %zu times in %.0f s: replanning does not help, recovering",
        blocked_times_.size(), window.count());
      return fail("path blocked again after every replan");
    }
  }
  if (!start_client_->service_is_ready() || !plan_client_->action_server_is_ready()) {
    return fail(
      std::string(start_client_->get_service_name()) + " or compute_path is not available");
  }
  const uint64_t seq = ++seq_;
  kind_ = kind;
  request_goal_id_ = goal_id;
  request_time_ = std::chrono::steady_clock::now();
  result_.reset();
  error_.reset();
  plan_goal_.reset();

  const double solve_time = solveTime();
  // After a failure while moving, plan from just ahead of the reference: the end of the
  // segment may be the problem.
  const bool from_end = kind == Kind::NEXT_SEGMENT && failures_ == 0;
  switch (kind) {
    case Kind::BLOCKED: {
      const int replans = input<int>(*this, "replans", 0) + 1;
      setOutput("replans", replans);
      RCLCPP_WARN(logger_, "Path blocked ahead: REPLANNING (%d so far)", replans);
      break;
    }
    case Kind::NEXT_SEGMENT:
      RCLCPP_INFO(
        logger_, "Planning the next segment from %s (%.1f s)",
        from_end ? "the end of this one" : "ahead of the reference", solve_time);
      break;
    default:
      RCLCPP_INFO(logger_, "Planning to the goal (%.1f s)", solve_time);
      break;
  }

  // Where the plan must start: where the reference will be when the plan is ready (it keeps
  // moving meanwhile), the end of the current segment, or the hold point.
  auto req = std::make_shared<GetReplanStart::Request>();
  req->lookahead_time = solve_time + input<double>(*this, "lookahead_margin", 0.2);
  req->from_end = from_end;
  const geometry_msgs::msg::Point target = *goal;
  const double max_altitude = input<double>(*this, "max_altitude", 0.0);
  start_client_->async_send_request(
    req, [this, seq, target, solve_time, max_altitude](rclcpp::Client<GetReplanStart>::SharedFuture f) {
      if (seq != seq_) {return;}
      ComputePath::Goal g;
      g.start.header.frame_id = map_frame_;
      g.start.point = f.get()->start;
      g.goal.header.frame_id = map_frame_;
      g.goal.point = target;
      g.solve_time = solve_time;
      g.max_altitude = max_altitude;
      rclcpp_action::Client<ComputePath>::SendGoalOptions opts;
      opts.goal_response_callback = [this, seq](
        rclcpp_action::ClientGoalHandle<ComputePath>::SharedPtr gh) {
          if (seq != seq_) {return;}
          if (!gh) {
            error_ = "compute_path goal rejected";
            return;
          }
          plan_goal_ = gh;
        };
      opts.result_callback = [this, seq](
        const rclcpp_action::ClientGoalHandle<ComputePath>::WrappedResult & r) {
          if (seq != seq_) {return;}
          plan_goal_.reset();
          if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result) {
            result_ = *r.result;
          } else {
            error_ = r.result && !r.result->error_msg.empty() ?
              r.result->error_msg : std::string("compute_path failed");
          }
        };
      plan_client_->async_send_goal(g, opts);
    });
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus PlanSegment::onRunning()
{
  // A new goal: the plan in flight is for the old one.
  const uint64_t goal_id = input<uint64_t>(*this, "goal_id", 0);
  if (goal_id != request_goal_id_) {
    cancel();
    return goal_id == 0 ? BT::NodeStatus::SUCCESS : start(Kind::NEW_GOAL);
  }
  // A plan of the next segment starts beyond the block: replace it. Other plans start
  // before the braking point and are planned against the current map: keep them.
  if (kind_ == Kind::NEXT_SEGMENT && currentSegmentBlocked()) {
    cancel();
    return start(Kind::BLOCKED);
  }
  if (result_) {
    failures_ = 0;
    ++last_path_id_;
    setOutput("path", result_->path);
    setOutput("final", static_cast<bool>(result_->final));
    setOutput("path_id", last_path_id_);
    setOutput("path_goal_id", request_goal_id_);
    result_.reset();
    kind_ = Kind::NONE;
    return BT::NodeStatus::SUCCESS;
  }
  if (error_) {
    const std::string why = *error_;
    error_.reset();
    ++failures_;
    RCLCPP_WARN(
      logger_, "No path (%s), %d failure%s in a row", why.c_str(), failures_,
      failures_ > 1 ? "s" : "");
    kind_ = Kind::NONE;
    return fail("no path to the goal: " + why);
  }
  const double waited =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - request_time_).count();
  if (waited > solveTime() + input<double>(*this, "server_timeout", 5.0)) {
    cancel();
    ++failures_;
    return fail("no answer from the planner server");
  }
  return BT::NodeStatus::RUNNING;
}

void PlanSegment::cancel()
{
  ++seq_;  // drop the answers of the request in flight
  if (plan_goal_) {
    try {
      plan_client_->async_cancel_goal(plan_goal_);
    } catch (const std::exception &) {
      // already finished
    }
  }
  plan_goal_.reset();
  result_.reset();
  error_.reset();
  kind_ = Kind::NONE;
}

void PlanSegment::onHalted()
{
  cancel();
  failures_ = 0;
}

BT::NodeStatus PlanSegment::fail(const std::string & why)
{
  setError(config(), why);
  return BT::NodeStatus::FAILURE;
}

// ============================================================================
// FollowPath
// ============================================================================

FollowPath::FollowPath(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), logger_(rclcpp::get_logger("navigator"))
{
  auto node = lockNode(config);
  logger_ = node->get_logger();
  client_ = rclcpp_action::create_client<Action>(
    node, input<std::string>(*this, "follow_path_action", "follow_path"));
}

BT::PortsList FollowPath::providedPorts()
{
  return {
    BT::InputPort<nav_msgs::msg::Path>("path", "newest path (PlanSegment)"),
    BT::InputPort<bool>("final", "it ends at the goal"),
    BT::InputPort<uint64_t>("path_id", "its id: a new id sends a new follow_path goal"),
    BT::BidirectionalPort<uint64_t>(
      "path_goal_id", "goal_id the path belongs to (reset to 0 to ask for a new plan)"),
    BT::InputPort<uint64_t>("goal_id", "current navigation goal"),
    BT::InputPort<std::string>("follow_path_action", "follow_path", "controller server action"),
    BT::OutputPort<uint64_t>("segment_id", "path_id of the segment being flown"),
    BT::OutputPort<bool>("segment_final", "that segment ends at the goal"),
    BT::OutputPort<double>("distance_remaining", "[m] left on that segment"),
    BT::OutputPort<bool>("blocked", "the controller reports that segment blocked"),
  };
}

bool FollowPath::send(
  const nav_msgs::msg::Path & path, uint64_t path_id, uint64_t path_goal_id, bool final)
{
  if (!client_->action_server_is_ready()) {return false;}
  const uint64_t seq = ++seq_;
  sent_id_ = path_id;
  sent_goal_id_ = path_goal_id;
  sent_final_ = final;
  pending_ = true;
  halted_ = false;
  rejected_.reset();
  Action::Goal g;
  g.path = path;
  g.final = final;
  rclcpp_action::Client<Action>::SendGoalOptions opts;
  opts.goal_response_callback = [this, seq](GoalHandle::SharedPtr gh) {
      if (seq != seq_) {
        // Accepted after a halt: nobody follows it any more.
        if (gh && halted_) {
          try {client_->async_cancel_goal(gh);} catch (const std::exception &) {}
        }
        return;
      }
      pending_ = false;
      if (!gh) {
        rejected_ = "follow_path goal rejected";
        return;
      }
      goal_handle_ = gh;
      result_.reset();
      segment_id_ = sent_id_;
      segment_goal_id_ = sent_goal_id_;
      segment_final_ = sent_final_;
      blocked_ = false;
      // Until the first feedback: the whole path is ahead (nav_msgs/Path has no length).
      distance_remaining_ = 1e9;
    };
  opts.feedback_callback = [this](
    GoalHandle::SharedPtr gh, const std::shared_ptr<const Action::Feedback> fb) {
      if (gh != goal_handle_) {return;}
      distance_remaining_ = fb->distance_remaining;
      blocked_ = fb->blocked;
    };
  opts.result_callback = [this](const GoalHandle::WrappedResult & r) {
      if (!goal_handle_ || r.goal_id != goal_handle_->get_goal_id()) {return;}
      goal_handle_.reset();
      result_ = r;
    };
  client_->async_send_goal(g, opts);
  return true;
}

BT::NodeStatus FollowPath::update()
{
  const auto path_id = getInput<uint64_t>("path_id");
  if (!path_id) {return BT::NodeStatus::RUNNING;}  // nothing planned yet
  if (*path_id != sent_id_) {
    const auto path = getInput<nav_msgs::msg::Path>("path");
    if (!path) {return fail("path_id is set but path is not");}
    const uint64_t path_goal_id = input<uint64_t>(*this, "path_goal_id", 0);
    if (!send(*path, *path_id, path_goal_id, input<bool>(*this, "final", true))) {
      return fail("controller server (follow_path) is not available");
    }
  }
  if (rejected_) {return fail(*rejected_);}

  if (result_) {
    const auto r = std::move(*result_);
    result_.reset();
    const uint16_t code = r.result ? r.result->error_code : Action::Result::NONE;
    const std::string msg = r.result ? r.result->error_msg : std::string();
    if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
      // A final path of an earlier goal may end while the new goal is being planned.
      if (segment_goal_id_ == input<uint64_t>(*this, "goal_id", 0)) {
        RCLCPP_INFO(logger_, "GOAL REACHED");
        return BT::NodeStatus::SUCCESS;
      }
    } else if (code == Action::Result::REPLACED) {
      // replaced by a newer path of ours
    } else if (code == Action::Result::INVALID_PATH) {
      // Degenerate intermediate segment: the controller hovers; plan again from there.
      RCLCPP_WARN(logger_, "Controller rejected the segment (%s): planning again", msg.c_str());
      setOutput("path_goal_id", static_cast<uint64_t>(0));
    } else if (code == Action::Result::PILOT_OVERRIDE || code == Action::Result::FAILSAFE) {
      // The pilot or PX4's failsafe flies the vehicle now: no recovery may command it, the
      // navigation ends here (the navigator reads abort_navigation after the tick).
      RCLCPP_WARN(logger_, "Controller stopped the path: %s", msg.c_str());
      config().blackboard->rootBlackboard()->set<std::string>(
        "abort_navigation", msg.empty() ? std::string("vehicle taken over") : msg);
      return fail("controller: " + (msg.empty() ? std::string("vehicle taken over") : msg));
    } else {
      RCLCPP_WARN(logger_, "Controller stopped the path: %s", msg.c_str());
      return fail("controller: " + (msg.empty() ? std::string("path aborted") : msg));
    }
  }

  setOutput("segment_id", segment_id_);
  setOutput("segment_final", segment_final_);
  setOutput("distance_remaining", distance_remaining_);
  setOutput("blocked", blocked_);
  return BT::NodeStatus::RUNNING;
}

void FollowPath::onHalted()
{
  ++seq_;
  halted_ = true;
  if (goal_handle_) {
    // The controller brakes along the path, then hovers.
    try {client_->async_cancel_goal(goal_handle_);} catch (const std::exception &) {}
  }
  goal_handle_.reset();
  result_.reset();
  pending_ = false;
  blocked_ = false;
  // The vehicle stops: whatever runs next (a retry, a recovery) needs a new plan from there.
  setOutput("path_goal_id", static_cast<uint64_t>(0));
}

BT::NodeStatus FollowPath::fail(const std::string & why)
{
  // Failing is not halting: stop a path that may still be flown (brake, then hover).
  onHalted();
  setError(config(), why);
  return BT::NodeStatus::FAILURE;
}

// ============================================================================
// Behaviors (uav_behavior_server actions)
// ============================================================================

template<typename ActionT>
BehaviorAction<ActionT>::BehaviorAction(
  const std::string & name, const BT::NodeConfig & config, const std::string & default_action)
: BT::StatefulActionNode(name, config), logger_(rclcpp::get_logger("navigator"))
{
  auto node = lockNode(config);
  logger_ = node->get_logger();
  action_name_ = input<std::string>(*this, "action_name", default_action);
  client_ = rclcpp_action::create_client<ActionT>(node, action_name_);
}

template<typename ActionT>
BT::PortsList BehaviorAction<ActionT>::basePorts(const std::string & default_action, double default_timeout)
{
  return {
    BT::InputPort<std::string>("action_name", default_action, "behavior server action"),
    BT::InputPort<double>("timeout", default_timeout, "[s] give up after this long"),
  };
}

template<typename ActionT>
BT::NodeStatus BehaviorAction<ActionT>::onStart()
{
  // The pilot or PX4's failsafe flies the vehicle (FollowPath saw it in this tick): a
  // recovery must not command it.
  std::string taken_over;
  if (config().blackboard->rootBlackboard()->get("abort_navigation", taken_over) &&
    !taken_over.empty())
  {
    return fail(action_name_ + " not started: " + taken_over);
  }
  if (!client_->action_server_is_ready()) {
    return fail(action_name_ + " is not available");
  }
  const uint64_t seq = ++seq_;
  result_.reset();
  rejected_.reset();
  goal_handle_.reset();
  started_ = std::chrono::steady_clock::now();
  typename rclcpp_action::Client<ActionT>::SendGoalOptions opts;
  opts.goal_response_callback = [this, seq](typename GoalHandle::SharedPtr gh) {
      if (seq != seq_) {
        if (gh) {try {client_->async_cancel_goal(gh);} catch (const std::exception &) {}}
        return;
      }
      if (!gh) {rejected_ = action_name_ + " goal rejected";} else {goal_handle_ = gh;}
    };
  opts.result_callback = [this, seq](const typename GoalHandle::WrappedResult & r) {
      if (seq == seq_) {result_ = r;}
    };
  RCLCPP_INFO(logger_, "RECOVERY: %s", name().c_str());
  client_->async_send_goal(makeGoal(), opts);
  return BT::NodeStatus::RUNNING;
}

template<typename ActionT>
BT::NodeStatus BehaviorAction<ActionT>::onRunning()
{
  if (rejected_) {return fail(*rejected_);}
  if (result_) {
    const auto r = std::move(*result_);
    result_.reset();
    goal_handle_.reset();
    if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result) {
      onSuccess(*r.result);
      return BT::NodeStatus::SUCCESS;
    }
    return fail(name() + ": " + (r.result && !r.result->error_msg.empty() ? r.result->error_msg : "failed"));
  }
  const double waited =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
  if (waited > input<double>(*this, "timeout", 30.0)) {
    onHalted();
    return fail(name() + ": no result in time");
  }
  return BT::NodeStatus::RUNNING;
}

template<typename ActionT>
void BehaviorAction<ActionT>::onHalted()
{
  ++seq_;
  if (goal_handle_) {
    try {client_->async_cancel_goal(goal_handle_);} catch (const std::exception &) {}
  }
  goal_handle_.reset();
  result_.reset();
}

template<typename ActionT>
BT::NodeStatus BehaviorAction<ActionT>::fail(const std::string & why)
{
  RCLCPP_WARN(logger_, "%s", why.c_str());
  setError(config(), why);
  return BT::NodeStatus::FAILURE;
}

Climb::Climb(const std::string & name, const BT::NodeConfig & config)
: BehaviorAction(name, config, "climb")
{}

BT::PortsList Climb::providedPorts()
{
  auto ports = basePorts("climb", 30.0);
  ports.merge(BT::PortsList{
    BT::InputPort<double>("height", 2.0, "[m] to climb"),
    BT::InputPort<double>("max_altitude", 0.0, "[m] absolute cap (0: the server's bounds.ceiling)"),
    BT::InputPort<double>("dwell_time", 1.5, "[s] hover at the top, the lidar maps what is in view"),
    BT::InputPort<double>("raise_planning_to", 0.0, "[m] written to planning_max_altitude on success"),
    BT::OutputPort<double>("planning_max_altitude", "remap to PlanSegment's max_altitude entry"),
  });
  return ports;
}

uav_nav_msgs::action::Climb::Goal Climb::makeGoal()
{
  uav_nav_msgs::action::Climb::Goal g;
  g.height = input<double>(*this, "height", 2.0);
  g.max_altitude = input<double>(*this, "max_altitude", 0.0);
  g.dwell_time = input<double>(*this, "dwell_time", 1.5);
  return g;
}

void Climb::onSuccess(const uav_nav_msgs::action::Climb::Result & r)
{
  RCLCPP_INFO(logger_, "Climbed %.1f m, now at %.1f m", r.climbed, r.altitude);
  const double raise = input<double>(*this, "raise_planning_to", 0.0);
  if (raise > 0.0) {setOutput("planning_max_altitude", std::max(raise, r.altitude));}
}

BackUp::BackUp(const std::string & name, const BT::NodeConfig & config)
: BehaviorAction(name, config, "back_up")
{}

BT::PortsList BackUp::providedPorts()
{
  auto ports = basePorts("back_up", 30.0);
  ports.merge(BT::PortsList{BT::InputPort<double>("distance", 3.0, "[m] back along the way flown")});
  return ports;
}

uav_nav_msgs::action::BackUp::Goal BackUp::makeGoal()
{
  uav_nav_msgs::action::BackUp::Goal g;
  g.distance = input<double>(*this, "distance", 3.0);
  return g;
}

Wait::Wait(const std::string & name, const BT::NodeConfig & config)
: BehaviorAction(name, config, "wait")
{}

BT::PortsList Wait::providedPorts()
{
  auto ports = basePorts("wait", 60.0);
  ports.merge(BT::PortsList{
    BT::InputPort<double>("duration", 5.0, "[s] at most"),
    BT::InputPort<double>("clear_radius", 0.0, "[m] done once nothing moving is this close (0: full duration)"),
  });
  return ports;
}

uav_nav_msgs::action::Wait::Goal Wait::makeGoal()
{
  uav_nav_msgs::action::Wait::Goal g;
  g.duration = input<double>(*this, "duration", 5.0);
  g.clear_radius = input<double>(*this, "clear_radius", 0.0);
  return g;
}

template class BehaviorAction<uav_nav_msgs::action::Climb>;
template class BehaviorAction<uav_nav_msgs::action::BackUp>;
template class BehaviorAction<uav_nav_msgs::action::Wait>;

}  // namespace uav_navigator

#include <behaviortree_cpp/bt_factory.h>
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<uav_navigator::WaitForAirborne>("WaitForAirborne");
  factory.registerNodeType<uav_navigator::PlanSegment>("PlanSegment");
  factory.registerNodeType<uav_navigator::FollowPath>("FollowPath");
  factory.registerNodeType<uav_navigator::Climb>("Climb");
  factory.registerNodeType<uav_navigator::BackUp>("BackUp");
  factory.registerNodeType<uav_navigator::Wait>("Wait");
}
