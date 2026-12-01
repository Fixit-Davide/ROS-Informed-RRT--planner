#include "uav_behavior_server/behavior_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace uav_behavior_server
{

namespace
{

Eigen::Vector3d toVec(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 3) {throw std::invalid_argument(name + " must have 3 elements");}
  return {v[0], v[1], v[2]};
}

Eigen::Vector3d toVec(const geometry_msgs::msg::Point & p) {return {p.x, p.y, p.z};}

}  // namespace

BehaviorServer::BehaviorServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("behavior_server", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::vector<double>>("robot.size", {0.90, 0.90, 0.60});
  declare_parameter<std::vector<double>>("bounds.max", {20.0, 20.0, 4.0});
  declare_parameter<double>("bounds.ceiling", 0.0);  // 0: bounds.max z
  declare_parameter<std::string>("topics.controller_state", "/controller_server/state");
  declare_parameter<std::string>("topics.map", "voxel_map");
  declare_parameter<std::string>("topics.map_updates", "voxel_map_updates");
  declare_parameter<std::string>("map_source", "full");
  declare_parameter<std::string>("follow_path_action", "follow_path");
  declare_parameter<double>("rate_hz", 10.0);
  declare_parameter<double>("hover_timeout", 5.0);
  declare_parameter<double>("blocked_timeout", 3.0);
  declare_parameter<double>("climb.step", 0.1);
  declare_parameter<double>("climb.min_height", 0.3);
  declare_parameter<bool>("climb.require_seen", true);
  declare_parameter<double>("back_up.min_distance", 0.5);
  declare_parameter<double>("back_up.step", 0.1);
  declare_parameter<double>("back_up.trail_spacing", 0.3);
  declare_parameter<double>("back_up.trail_length", 60.0);
  declare_parameter<std::string>("dynamic_obstacles.topic", "");
  declare_parameter<double>("dynamic_obstacles.timeout", 0.5);
  declare_parameter<double>("dynamic_obstacles.margin", 0.1);
}

BehaviorServer::~BehaviorServer() = default;

BehaviorServer::CallbackReturn BehaviorServer::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    robot_size_ = toVec(get_parameter("robot.size").as_double_array(), "robot.size");
    const double top = toVec(get_parameter("bounds.max").as_double_array(), "bounds.max").z();
    ceiling_ = std::max(top, get_parameter("bounds.ceiling").as_double());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  map_frame_ = get_parameter("map_frame").as_string();
  state_topic_ = get_parameter("topics.controller_state").as_string();
  map_topic_ = get_parameter("topics.map").as_string();
  map_updates_topic_ = get_parameter("topics.map_updates").as_string();
  map_source_ = get_parameter("map_source").as_string();
  follow_action_ = get_parameter("follow_path_action").as_string();
  rate_hz_ = get_parameter("rate_hz").as_double();
  hover_timeout_ = get_parameter("hover_timeout").as_double();
  blocked_timeout_ = get_parameter("blocked_timeout").as_double();
  climb_step_ = get_parameter("climb.step").as_double();
  climb_min_height_ = get_parameter("climb.min_height").as_double();
  climb_require_seen_ = get_parameter("climb.require_seen").as_bool();
  back_up_min_distance_ = get_parameter("back_up.min_distance").as_double();
  back_up_step_ = get_parameter("back_up.step").as_double();
  obstacles_topic_ = get_parameter("dynamic_obstacles.topic").as_string();
  obstacles_timeout_ = get_parameter("dynamic_obstacles.timeout").as_double();
  obstacle_margin_ = get_parameter("dynamic_obstacles.margin").as_double();
  if (!(rate_hz_ > 0.0) || !(climb_step_ > 0.0) || !(back_up_step_ > 0.0)) {
    RCLCPP_ERROR(get_logger(), "rate_hz, climb.step and back_up.step must be > 0");
    return CallbackReturn::FAILURE;
  }
  if (map_source_ != "full" && map_source_ != "updates") {
    RCLCPP_ERROR(get_logger(), "map_source must be \"full\" or \"updates\"");
    return CallbackReturn::FAILURE;
  }
  trail_ = std::make_unique<Trail>(
    get_parameter("back_up.trail_spacing").as_double(), get_parameter("back_up.trail_length").as_double());
  follow_client_ = rclcpp_action::create_client<FollowPath>(this, follow_action_);
  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("none");
  diagnostics_->add("behaviors", this, &BehaviorServer::diagnose);
  RCLCPP_INFO(
    get_logger(), "Configured: climb up to %.1f m%s, paths to %s, moving objects from %s", ceiling_,
    climb_require_seen_ ? " through seen space only" : "", follow_action_.c_str(),
    obstacles_topic_.empty() ? "(off)" : obstacles_topic_.c_str());
  return CallbackReturn::SUCCESS;
}

template<typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr BehaviorServer::makeServer(
  const std::string & name, Kind kind,
  std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>> Job::* slot)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  return rclcpp_action::create_server<ActionT>(
    this, name,
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this, kind, slot, name](const std::shared_ptr<GoalHandle> gh) {
      if (job_) {
        // The newest request wins, as in Nav2: the tree gave up on the running behaviour (its
        // timeout) and its cancel may not have arrived yet. Refusing here made every
        // recovery after it fail at once ("climb is running") and aborted the navigation.
        // The new job starts by waiting for the vehicle to hover, so it begins after the
        // controller has braked to a stop on the old one's path.
        RCLCPP_WARN(
          get_logger(), "Behavior %s preempts %s", name.c_str(), kindName(job_->kind));
        cancelFollow();
        finish(Climb::Result::CANCELED, "preempted by " + name);
      }
      Job job;
      job.kind = kind;
      job.phase = kind == Kind::WAIT ? Phase::WAITING : Phase::WAIT_HOVER;
      job.started = job.phase_started = now();
      job.seq = ++seq_;
      job.*slot = gh;
      if (controller_) {job.origin = toVec(controller_->hold_position);}
      job_ = std::move(job);
      ++runs_[static_cast<int>(kind)];
      RCLCPP_INFO(get_logger(), "Behavior %s started", name.c_str());
      tick();
    });
}

BehaviorServer::CallbackReturn BehaviorServer::on_activate(const rclcpp_lifecycle::State &)
{
  state_sub_ = create_subscription<ControllerState>(
    state_topic_, rclcpp::QoS(1).transient_local(), [this](ControllerState::SharedPtr m) {
      controller_ = *m;
      if (m->state == ControllerState::PRE_OFFBOARD || m->state == ControllerState::WAIT_FOR_ODOM) {
        trail_->clear();  // a new flight
      } else if (recording_ && (m->state == ControllerState::HOVER || m->state == ControllerState::FOLLOW_PATH)) {
        trail_->add(toVec(m->position));
      }
    });
  map_sub_ = std::make_unique<uav_nav_core::MapSubscription>(
    *this, map_source_, map_topic_, map_updates_topic_,
    [this](std::shared_ptr<const uav_nav_core::VoxelMap> m) {if (m) {map_ = m->snapshot;}});
  obstacles_sub_ = std::make_unique<uav_nav_core::DynamicObstacleSubscription>(*this, obstacles_topic_);
  climb_server_ = makeServer<Climb>("climb", Kind::CLIMB, &Job::climb);
  back_up_server_ = makeServer<BackUp>("back_up", Kind::BACK_UP, &Job::back_up);
  wait_server_ = makeServer<Wait>("wait", Kind::WAIT, &Job::wait);
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz_), [this]() {tick();});
  return CallbackReturn::SUCCESS;
}

BehaviorServer::CallbackReturn BehaviorServer::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (job_) {
    cancelFollow();
    finish(Climb::Result::CANCELED, "behavior server deactivated");
  }
  timer_.reset();
  climb_server_.reset();
  back_up_server_.reset();
  wait_server_.reset();
  obstacles_sub_.reset();
  map_sub_.reset();
  state_sub_.reset();
  return CallbackReturn::SUCCESS;
}

BehaviorServer::CallbackReturn BehaviorServer::on_cleanup(const rclcpp_lifecycle::State &)
{
  diagnostics_.reset();
  follow_client_.reset();
  trail_.reset();
  map_.reset();
  controller_.reset();
  return CallbackReturn::SUCCESS;
}

BehaviorServer::CallbackReturn BehaviorServer::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (timer_) {on_deactivate(state);}
  return on_cleanup(state);
}

const char * BehaviorServer::kindName(Kind k)
{
  switch (k) {
    case Kind::CLIMB: return "climb";
    case Kind::BACK_UP: return "back_up";
    case Kind::WAIT: return "wait";
    default: return "none";
  }
}

bool BehaviorServer::hovering() const
{
  return controller_ && controller_->state == ControllerState::HOVER;
}

bool BehaviorServer::airborne() const
{
  return controller_ && (controller_->state == ControllerState::HOVER ||
         controller_->state == ControllerState::FOLLOW_PATH ||
         controller_->state == ControllerState::TAKEOFF);
}

std::shared_ptr<const uav_nav_core::CollisionWorld> BehaviorServer::world(const rclcpp::Time & t) const
{
  auto boxes = obstacles_sub_ ?
    obstacles_sub_->boxes(t, obstacles_timeout_, 1.0, obstacle_margin_) :
    std::vector<Eigen::AlignedBox3d>{};
  return std::make_shared<const uav_nav_core::CollisionWorld>(map_, robot_size_, std::move(boxes));
}

size_t BehaviorServer::obstaclesNear(const rclcpp::Time & t, double radius) const
{
  if (!obstacles_sub_ || !controller_) {return 0;}
  const Eigen::Vector3d p = toVec(controller_->position);
  size_t n = 0;
  for (const auto & box : obstacles_sub_->boxes(t, obstacles_timeout_, 0.0, 0.0)) {
    n += box.exteriorDistance(p) < radius;
  }
  return n;
}

bool BehaviorServer::sendPath(const std::vector<Eigen::Vector3d> & path)
{
  if (!job_ || !follow_client_->action_server_is_ready()) {return false;}
  FollowPath::Goal g;
  g.final = true;
  g.path.header.frame_id = map_frame_;
  g.path.header.stamp = now();
  for (const auto & p : path) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = g.path.header;
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.w = 1.0;
    g.path.poses.push_back(ps);
  }
  const uint64_t seq = job_->seq;
  rclcpp_action::Client<FollowPath>::SendGoalOptions opts;
  opts.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<FollowPath>::SharedPtr gh) {
      if (!job_ || job_->seq != seq) {
        if (gh) {try {follow_client_->async_cancel_goal(gh);} catch (const std::exception &) {}}
        return;
      }
      if (!gh) {job_->follow_error = "the controller rejected the path"; return;}
      job_->follow = gh;
    };
  opts.feedback_callback = [this, seq](
    rclcpp_action::ClientGoalHandle<FollowPath>::SharedPtr,
    const std::shared_ptr<const FollowPath::Feedback> fb) {
      if (!job_ || job_->seq != seq) {return;}
      if (!fb->blocked) {
        job_->blocked_since.reset();
      } else if (!job_->blocked_since) {
        job_->blocked_since = now();
      }
    };
  opts.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<FollowPath>::WrappedResult & r) {
      if (!job_ || job_->seq != seq) {return;}
      job_->follow_result = r;
    };
  follow_client_->async_send_goal(g, opts);
  return true;
}

bool BehaviorServer::blockedTooLong(const rclcpp::Time & t)
{
  if (!job_ || !job_->blocked_since || blocked_timeout_ <= 0.0) {return false;}
  const double blocked = (t - *job_->blocked_since).seconds();
  if (blocked < blocked_timeout_) {return false;}
  // The controller holds before the block and waits: a moving object sitting in the way, or
  // a voxel mapped on the path. Waiting out the tree's timeout only delays the next recovery.
  cancelFollow();
  char why[96];
  std::snprintf(why, sizeof(why), "path blocked for %.1f s", blocked);
  finish(Climb::Result::CONTROLLER_FAILED, why);
  return true;
}

void BehaviorServer::cancelFollow()
{
  if (job_ && job_->follow) {
    // The controller brakes along the path, then hovers.
    try {follow_client_->async_cancel_goal(job_->follow);} catch (const std::exception &) {}
    job_->follow.reset();
  }
}

void BehaviorServer::finish(uint16_t code, const std::string & msg)
{
  if (!job_) {return;}
  Job job = std::move(*job_);
  job_.reset();
  recording_ = true;
  const double z = controller_ ? controller_->position.z : job.origin.z();
  const double waited = (now() - job.started).seconds();
  const bool ok = code == Climb::Result::NONE;
  if (ok) {++succeeded_[static_cast<int>(job.kind)];}
  last_outcome_ = std::string(kindName(job.kind)) + ": " + (ok ? "done" : msg);
  if (ok) {
    RCLCPP_INFO(get_logger(), "Behavior %s done%s%s", kindName(job.kind), msg.empty() ? "" : ": ", msg.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "Behavior %s failed: %s", kindName(job.kind), msg.c_str());
  }
  const auto end = [code, &msg](auto & gh, auto result) {
      result->error_code = code;
      result->error_msg = msg;
      if (!gh->is_active()) {return;}
      if (code == 0) {
        gh->succeed(result);
      } else if (gh->is_canceling()) {
        gh->canceled(result);
      } else {
        gh->abort(result);
      }
    };
  if (job.climb) {
    auto r = std::make_shared<Climb::Result>();
    r->altitude = z;
    r->climbed = std::max(0.0, z - job.origin.z());
    end(job.climb, r);
  } else if (job.back_up) {
    auto r = std::make_shared<BackUp::Result>();
    r->distance = ok ? job.path_length : 0.0;
    end(job.back_up, r);
  } else if (job.wait) {
    auto r = std::make_shared<Wait::Result>();
    r->cleared = job.cleared;
    r->waited = waited;
    end(job.wait, r);
  }
}

void BehaviorServer::tick()
{
  if (!job_) {return;}
  const rclcpp::Time t = now();
  // The client gave up on it: stop what was started (the controller brakes and hovers).
  const bool canceling = (job_->climb && job_->climb->is_canceling()) ||
    (job_->back_up && job_->back_up->is_canceling()) || (job_->wait && job_->wait->is_canceling());
  if (canceling) {
    cancelFollow();
    finish(Climb::Result::CANCELED, "canceled");
    return;
  }
  switch (job_->kind) {
    case Kind::CLIMB: tickClimb(t); break;
    case Kind::BACK_UP: tickBackUp(t); break;
    case Kind::WAIT: tickWait(t); break;
    default: break;
  }
}

void BehaviorServer::tickClimb(const rclcpp::Time & t)
{
  Job & job = *job_;
  const auto goal = job.climb->get_goal();
  switch (job.phase) {
    case Phase::WAIT_HOVER: {
      if (!airborne()) {
        finish(Climb::Result::NOT_AIRBORNE, "the vehicle is not airborne");
        return;
      }
      if (!hovering()) {
        // The navigator canceled its path: the controller is still braking along it.
        if ((t - job.phase_started).seconds() > hover_timeout_) {
          finish(Climb::Result::NOT_AIRBORNE, "the controller did not stop to hover");
        }
        return;
      }
      if (!map_) {
        finish(Climb::Result::NO_SPACE, "no map yet");
        return;
      }
      const Eigen::Vector3d p = toVec(controller_->hold_position);
      job.origin = p;
      const double z_max = std::min(
        p.z() + std::max(goal->height, 0.0), goal->max_altitude > 0.0 ? std::min(goal->max_altitude, ceiling_) : ceiling_);
      const double z = climbAltitude(*world(t), p, z_max, climb_step_, climb_require_seen_);
      if (z - p.z() < climb_min_height_) {
        finish(
          Climb::Result::NO_SPACE, climb_require_seen_ && map_ && !map_->tracksSeen() ?
          "the map has no seen layer (climb.require_seen)" :
          "no free" + std::string(climb_require_seen_ ? ", seen" : "") + " space above");
        return;
      }
      RCLCPP_INFO(
        get_logger(), "Climbing %.1f m to %.1f m (asked %.1f m)", z - p.z(), z, goal->height);
      job.path_length = z - p.z();
      if (!sendPath({p, Eigen::Vector3d(p.x(), p.y(), z)})) {
        finish(Climb::Result::CONTROLLER_FAILED, "follow_path is not available");
        return;
      }
      job.phase = Phase::FOLLOW;
      job.phase_started = t;
      return;
    }
    case Phase::FOLLOW: {
      auto fb = std::make_shared<Climb::Feedback>();
      fb->altitude = controller_ ? controller_->position.z : 0.0;
      job.climb->publish_feedback(fb);
      if (blockedTooLong(t)) {return;}
      if (job.follow_error) {
        finish(Climb::Result::CONTROLLER_FAILED, *job.follow_error);
      } else if (job.follow_result) {
        if (job.follow_result->code == rclcpp_action::ResultCode::SUCCEEDED) {
          job.phase = Phase::DWELL;
          job.phase_started = t;
        } else {
          const auto & r = job.follow_result->result;
          finish(Climb::Result::CONTROLLER_FAILED, "controller: " + (r ? r->error_msg : std::string("aborted")));
        }
      }
      return;
    }
    case Phase::DWELL:
      // Hover so the lidar maps what is now in view.
      if ((t - job.phase_started).seconds() >= goal->dwell_time) {finish(Climb::Result::NONE, "");}
      return;
    default:
      return;
  }
}

void BehaviorServer::tickBackUp(const rclcpp::Time & t)
{
  Job & job = *job_;
  const auto goal = job.back_up->get_goal();
  switch (job.phase) {
    case Phase::WAIT_HOVER: {
      if (!airborne()) {
        finish(BackUp::Result::NOT_AIRBORNE, "the vehicle is not airborne");
        return;
      }
      if (!hovering()) {
        if ((t - job.phase_started).seconds() > hover_timeout_) {
          finish(BackUp::Result::NOT_AIRBORNE, "the controller did not stop to hover");
        }
        return;
      }
      const Eigen::Vector3d p = toVec(controller_->hold_position);
      job.origin = p;
      const auto path = backUpPath(*world(t), trail_->points(), p, goal->distance, back_up_step_);
      double len = 0.0;
      for (size_t i = 1; i < path.size(); ++i) {len += (path[i] - path[i - 1]).norm();}
      if (path.size() < 2 || len < back_up_min_distance_) {
        finish(BackUp::Result::NO_SPACE, trail_->points().empty() ?
          "no way back recorded" : "the way back is blocked");
        return;
      }
      RCLCPP_INFO(get_logger(), "Backing up %.1f m along the way flown", len);
      job.path_length = len;
      recording_ = false;
      if (!sendPath(path)) {
        finish(BackUp::Result::CONTROLLER_FAILED, "follow_path is not available");
        return;
      }
      job.phase = Phase::FOLLOW;
      job.phase_started = t;
      return;
    }
    case Phase::FOLLOW: {
      auto fb = std::make_shared<BackUp::Feedback>();
      if (controller_) {
        fb->distance_remaining = std::max(0.0, job.path_length - (toVec(controller_->position) - job.origin).norm());
      }
      job.back_up->publish_feedback(fb);
      if (blockedTooLong(t)) {return;}
      if (job.follow_error) {
        finish(BackUp::Result::CONTROLLER_FAILED, *job.follow_error);
      } else if (job.follow_result) {
        if (job.follow_result->code == rclcpp_action::ResultCode::SUCCEEDED) {
          // The trail ends where the vehicle is now: the next back-up goes on from there.
          if (controller_) {trail_->truncateAt(toVec(controller_->position));}
          finish(BackUp::Result::NONE, "");
        } else {
          const auto & r = job.follow_result->result;
          finish(BackUp::Result::CONTROLLER_FAILED, "controller: " + (r ? r->error_msg : std::string("aborted")));
        }
      }
      return;
    }
    default:
      return;
  }
}

void BehaviorServer::tickWait(const rclcpp::Time & t)
{
  Job & job = *job_;
  const auto goal = job.wait->get_goal();
  const double waited = (t - job.started).seconds();
  const size_t near = goal->clear_radius > 0.0 ? obstaclesNear(t, goal->clear_radius) : 0;
  auto fb = std::make_shared<Wait::Feedback>();
  fb->remaining = std::max(0.0, goal->duration - waited);
  fb->obstacles_near = static_cast<uint32_t>(near);
  job.wait->publish_feedback(fb);
  // Give the perception a moment before calling it clear (an object may be about to show).
  if (goal->clear_radius > 0.0 && near == 0 && waited >= std::min(0.5, goal->duration)) {
    job.cleared = true;
    char why[64];
    std::snprintf(why, sizeof(why), "nothing moving within %.1f m", goal->clear_radius);
    finish(Wait::Result::NONE, why);
  } else if (waited >= goal->duration) {
    finish(Wait::Result::NONE, "");
  }
}

void BehaviorServer::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  if (!timer_) {
    stat.summary(DiagnosticStatus::WARN, "inactive");
  } else if (!controller_) {
    stat.summary(DiagnosticStatus::WARN, "no controller state on " + state_topic_);
  } else if (!follow_client_->action_server_is_ready()) {
    stat.summary(DiagnosticStatus::WARN, follow_action_ + " is not available");
  } else if (job_) {
    stat.summary(DiagnosticStatus::OK, std::string("running ") + kindName(job_->kind));
  } else {
    stat.summary(DiagnosticStatus::OK, "ready");
  }
  for (const Kind k : {Kind::CLIMB, Kind::BACK_UP, Kind::WAIT}) {
    stat.addf(std::string(kindName(k)) + " runs / done", "%zu / %zu", runs_[static_cast<int>(k)],
      succeeded_[static_cast<int>(k)]);
  }
  stat.addf("trail [m]", "%.1f", trail_ ? trail_->length() : 0.0);
  stat.add("map seen layer", map_ && map_->tracksSeen() ? "true" : "false");
  if (!last_outcome_.empty()) {stat.add("last outcome", last_outcome_);}
}

}  // namespace uav_behavior_server

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_behavior_server::BehaviorServer)
