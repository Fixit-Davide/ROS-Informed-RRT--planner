#include "uav_planner_server/planner_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "uav_nav_core/polyline.hpp"

namespace uav_planner_server
{

namespace
{

Eigen::Vector3d toVec(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 3) {throw std::invalid_argument(name + " must have 3 elements");}
  return {v[0], v[1], v[2]};
}

double secondsSince(std::chrono::steady_clock::time_point t0)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

PlannerServer::PlannerServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("planner_server", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::string>("topics.map", "voxel_map");
  declare_parameter<std::string>("topics.map_updates", "voxel_map_updates");
  declare_parameter<std::string>("map_source", "full");  // or "updates" (separate processes)
  declare_parameter<std::vector<double>>("robot.size", {0.90, 0.90, 0.60});
  declare_parameter<double>("robot.planning_margin", 0.15);
  declare_parameter<std::vector<double>>("bounds.min", {-20.0, -20.0, 0.5});
  declare_parameter<std::vector<double>>("bounds.max", {20.0, 20.0, 4.0});
  // Highest a request may raise the top of the planning volume (ComputePath max_altitude).
  // 0 or below bounds.max z: requests cannot raise it.
  declare_parameter<double>("bounds.ceiling", 0.0);
  // A route below bounds.max z longer than this many times the straight line (plus 2 m) is
  // also planned up to bounds.ceiling, and the cheaper one (length + climb cost) is flown: a
  // wall too long to go around is flown over. 0: never.
  declare_parameter<double>("route.raise_on_detour", 1.5);
  // Fly over a wall only where at least this fraction of the robot box has been seen above
  // it: over a wall whose top is not seen yet, the route is blocked again as soon as more of
  // the wall is mapped (a tall wall: once per scan). 0: off.
  declare_parameter<double>("route.over_seen_fraction", 0.6);
  declare_parameter<std::string>("dynamic_obstacles.topic", "");  // e.g. dynamic_obstacles
  declare_parameter<double>("dynamic_obstacles.timeout", 0.5);
  declare_parameter<double>("dynamic_obstacles.prediction_time", 2.0);
  declare_parameter<double>("dynamic_obstacles.margin", 0.1);
  declare_parameter<bool>("dynamic_obstacles.timed", true);
  declare_parameter<double>("dynamic_obstacles.arrival.fast_speed", 1.5);
  declare_parameter<double>("dynamic_obstacles.arrival.slow_speed", 0.75);
  declare_parameter<double>("dynamic_obstacles.arrival.slack", 0.5);
  declare_parameter<bool>("use_global", true);
  declare_parameter<std::string>("global_planner.plugin", "uav_planners::AStarPlanner");
  declare_parameter<std::string>("local_planner.plugin", "uav_planners::OmplLocalPlanner");
  // Keep flying the last A* route while it stays free and the goal is the same.
  declare_parameter<bool>("route_reuse.enabled", true);
  declare_parameter<double>("route_reuse.max_deviation", 2.0);
  declare_parameter<double>("local.horizon", 10.0);
  declare_parameter<double>("local.window_margin", 2.0);
  declare_parameter<bool>("local.direct_if_visible", true);
  declare_parameter<bool>("local.fallback_to_route", true);
  declare_parameter<double>("local.solve_time", 0.5);
  declare_parameter<double>("waypoint_spacing", 1.0);
  declare_parameter<double>("smoothing.max_radius", 0.0);  // 0: off
  declare_parameter<double>("smoothing.min_radius", 0.3);
  declare_parameter<double>("smoothing.step", 0.2);
  declare_parameter<double>("keep_clear.distance", 0.0);  // 0: off
  declare_parameter<int>("keep_clear.iterations", 30);
  declare_parameter<double>("keep_clear.step", 0.1);
  declare_parameter<double>("keep_clear.smoothing", 0.3);
  declare_parameter<double>("collision_check_resolution", 0.1);
  declare_parameter<double>("diagnostics.map_timeout", 3.0);
}

PlannerServer::~PlannerServer()
{
  stopWorker();
}

PlannerServer::CallbackReturn PlannerServer::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    map_frame_ = get_parameter("map_frame").as_string();
    map_topic_ = get_parameter("topics.map").as_string();
    map_updates_topic_ = get_parameter("topics.map_updates").as_string();
    map_source_ = get_parameter("map_source").as_string();
    if (map_source_ != "full" && map_source_ != "updates") {
      throw std::invalid_argument("map_source must be \"full\" or \"updates\"");
    }
    const Eigen::Vector3d size = toVec(get_parameter("robot.size").as_double_array(), "robot.size");
    // Paths are planned with a slightly larger box than the one the controller checks them
    // with, so a few new voxels next to a fresh path do not immediately trigger a replan.
    plan_box_ = size +
      Eigen::Vector3d::Constant(2.0 * get_parameter("robot.planning_margin").as_double());
    bounds_.min = toVec(get_parameter("bounds.min").as_double_array(), "bounds.min");
    bounds_.max = toVec(get_parameter("bounds.max").as_double_array(), "bounds.max");
    ceiling_ = std::max(get_parameter("bounds.ceiling").as_double(), bounds_.max.z());
    obstacles_topic_ = get_parameter("dynamic_obstacles.topic").as_string();
    obstacles_timeout_ = get_parameter("dynamic_obstacles.timeout").as_double();
    prediction_time_ = get_parameter("dynamic_obstacles.prediction_time").as_double();
    obstacle_margin_ = get_parameter("dynamic_obstacles.margin").as_double();
    timed_obstacles_ = get_parameter("dynamic_obstacles.timed").as_bool();
    arrival_.fast_speed = get_parameter("dynamic_obstacles.arrival.fast_speed").as_double();
    arrival_.slow_speed = get_parameter("dynamic_obstacles.arrival.slow_speed").as_double();
    arrival_.slack = get_parameter("dynamic_obstacles.arrival.slack").as_double();
    raise_on_detour_ = get_parameter("route.raise_on_detour").as_double();
    over_seen_fraction_ = get_parameter("route.over_seen_fraction").as_double();
    use_global_ = get_parameter("use_global").as_bool();
    horizon_ = get_parameter("local.horizon").as_double();
    reuse_route_ = get_parameter("route_reuse.enabled").as_bool();
    route_max_deviation_ = get_parameter("route_reuse.max_deviation").as_double();
    window_margin_ = get_parameter("local.window_margin").as_double();
    direct_if_visible_ = get_parameter("local.direct_if_visible").as_bool();
    fallback_to_route_ = get_parameter("local.fallback_to_route").as_bool();
    solve_time_ = get_parameter("local.solve_time").as_double();
    waypoint_spacing_ = get_parameter("waypoint_spacing").as_double();
    check_resolution_ = get_parameter("collision_check_resolution").as_double();
    rounding_.max_radius = std::max(0.0, get_parameter("smoothing.max_radius").as_double());
    rounding_.min_radius = get_parameter("smoothing.min_radius").as_double();
    rounding_.step = get_parameter("smoothing.step").as_double();
    rounding_.check_step = check_resolution_;
    keep_clear_.distance = std::max(0.0, get_parameter("keep_clear.distance").as_double());
    keep_clear_.iterations = static_cast<int>(get_parameter("keep_clear.iterations").as_int());
    keep_clear_.step = get_parameter("keep_clear.step").as_double();
    keep_clear_.smoothing = get_parameter("keep_clear.smoothing").as_double();
    keep_clear_.check_step = check_resolution_;
    if (keep_clear_.distance > 0.0 && (!(keep_clear_.step > 0.0) ||
      !(keep_clear_.smoothing >= 0.0) || !(keep_clear_.smoothing <= 0.5)))
    {
      throw std::invalid_argument("keep_clear.step must be > 0 and keep_clear.smoothing in [0, 0.5]");
    }
    if (rounding_.max_radius > 0.0 && (!(rounding_.min_radius > 0.0) || !(rounding_.step > 0.0))) {
      throw std::invalid_argument("smoothing.min_radius and smoothing.step must be > 0");
    }
    map_timeout_ = get_parameter("diagnostics.map_timeout").as_double();
    global_type_ = use_global_ ? get_parameter("global_planner.plugin").as_string() : "";
    local_type_ = get_parameter("local_planner.plugin").as_string();

    global_loader_ = std::make_unique<pluginlib::ClassLoader<uav_nav_core::GlobalPlanner>>(
      "uav_nav_core", "uav_nav_core::GlobalPlanner");
    local_loader_ = std::make_unique<pluginlib::ClassLoader<uav_nav_core::LocalPlanner>>(
      "uav_nav_core", "uav_nav_core::LocalPlanner");
    if (use_global_) {
      global_ = global_loader_->createSharedInstance(global_type_);
      global_->configure(shared_from_this(), "global_planner");
    }
    local_ = local_loader_->createSharedInstance(local_type_);
    local_->configure(shared_from_this(), "local_planner");
    // The route cost weights, if the global plugin has them (A* does).
    const auto weight = [this](const std::string & n) {
        return has_parameter(n) ? get_parameter(n).as_double() : 0.0;
      };
    climb_weight_ = weight("global_planner.climb_weight");
    descent_weight_ = weight("global_planner.descent_weight");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
    global_.reset();
    local_.reset();
    return CallbackReturn::FAILURE;
  }

  route_pub_ = create_publisher<nav_msgs::msg::Path>("~/global_path", rclcpp::QoS(1).transient_local());
  path_pub_ = create_publisher<nav_msgs::msg::Path>("~/local_path", rclcpp::QoS(1).transient_local());
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "~/path_markers", rclcpp::QoS(1).transient_local());
  RCLCPP_INFO(
    get_logger(), "Configured: %s, horizon %.1f m, planning box %.2f x %.2f x %.2f m, top %.1f m "
    "(ceiling %.1f m), moving objects from %s",
    use_global_ ? "global route + local path" : "local planner to the goal", horizon_,
    plan_box_.x(), plan_box_.y(), plan_box_.z(), bounds_.max.z(), ceiling_,
    obstacles_topic_.empty() ? "(off)" : obstacles_topic_.c_str());
  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("none");
  diagnostics_->add("planner", this, &PlannerServer::diagnose);
  return CallbackReturn::SUCCESS;
}

PlannerServer::CallbackReturn PlannerServer::on_activate(const rclcpp_lifecycle::State &)
{
  route_pub_->on_activate();
  path_pub_->on_activate();
  marker_pub_->on_activate();
  map_sub_ = std::make_unique<uav_nav_core::MapSubscription>(
    *this, map_source_, map_topic_, map_updates_topic_,
    [this](std::shared_ptr<const uav_nav_core::VoxelMap> m) {mapCallback(std::move(m));});
  obstacles_sub_ = std::make_unique<uav_nav_core::DynamicObstacleSubscription>(*this, obstacles_topic_);

  stop_ = false;
  worker_ = std::thread(&PlannerServer::worker, this);
  action_server_ = rclcpp_action::create_server<ComputePath>(
    this, "compute_path",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputePath::Goal>) {
      return stop_ ? rclcpp_action::GoalResponse::REJECT :
      rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<GoalHandle> gh) {
      // Latest goal wins: a goal still waiting is dropped, a running solve stops early.
      std::shared_ptr<GoalHandle> dropped;
      {
        std::lock_guard<std::mutex> lk(goal_mutex_);
        dropped = std::move(pending_);
        pending_ = gh;
      }
      if (dropped) {
        auto r = std::make_shared<ComputePath::Result>();
        r->error_code = ComputePath::Result::CANCELED;
        r->error_msg = "superseded by a newer goal";
        dropped->abort(r);
      }
      goal_cv_.notify_one();
    });
  return CallbackReturn::SUCCESS;
}

PlannerServer::CallbackReturn PlannerServer::on_deactivate(const rclcpp_lifecycle::State &)
{
  action_server_.reset();
  stopWorker();
  map_sub_.reset();
  obstacles_sub_.reset();
  route_pub_->on_deactivate();
  path_pub_->on_deactivate();
  marker_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

PlannerServer::CallbackReturn PlannerServer::on_cleanup(const rclcpp_lifecycle::State &)
{
  diagnostics_.reset();
  if (global_) {global_->cleanup();}
  if (local_) {local_->cleanup();}
  global_.reset();
  local_.reset();
  global_loader_.reset();
  local_loader_.reset();
  route_pub_.reset();
  path_pub_.reset();
  marker_pub_.reset();
  std::lock_guard<std::mutex> lk(world_mutex_);
  last_snapshot_.reset();
  return CallbackReturn::SUCCESS;
}

PlannerServer::CallbackReturn PlannerServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  action_server_.reset();
  stopWorker();
  map_sub_.reset();
  obstacles_sub_.reset();
  return CallbackReturn::SUCCESS;
}

void PlannerServer::stopWorker()
{
  {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    stop_ = true;
  }
  goal_cv_.notify_all();
  if (worker_.joinable()) {worker_.join();}
  std::shared_ptr<GoalHandle> dropped;
  {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    dropped = std::move(pending_);
  }
  if (dropped && dropped->is_active()) {
    auto r = std::make_shared<ComputePath::Result>();
    r->error_code = ComputePath::Result::CANCELED;
    r->error_msg = "planner server stopping";
    dropped->abort(r);
  }
}

void PlannerServer::mapCallback(std::shared_ptr<const uav_nav_core::VoxelMap> map)
{
  if (!map || !map->snapshot) {return;}
  if (!map->header.frame_id.empty() && map->header.frame_id != map_frame_ && !warned_frame_) {
    RCLCPP_WARN(
      get_logger(), "Map is in '%s', planning in '%s': set the same map_frame on both servers",
      map->header.frame_id.c_str(), map_frame_.c_str());
    warned_frame_ = true;
  }
  std::lock_guard<std::mutex> lk(world_mutex_);
  last_snapshot_ = map->snapshot;
  last_map_time_ = now();
}

std::vector<Eigen::Vector3d> PlannerServer::reuseRoute(
  const uav_nav_core::CollisionWorld & world, const Eigen::Vector3d & start,
  const Eigen::Vector3d & goal) const
{
  const auto & r = cached_route_;
  if (r.size() < 2 || !((goal - cached_goal_).norm() < 1e-6) || !world.isFree(start)) {return {};}
  // Where the start is along the route: the closest point of its closest segment.
  size_t best_i = 0;
  double best_d = std::numeric_limits<double>::max();
  Eigen::Vector3d best_q = r.front();
  for (size_t i = 0; i + 1 < r.size(); ++i) {
    const Eigen::Vector3d d = r[i + 1] - r[i];
    const double len2 = d.squaredNorm();
    const double t = len2 > 0.0 ? std::clamp((start - r[i]).dot(d) / len2, 0.0, 1.0) : 0.0;
    const Eigen::Vector3d q = r[i] + t * d;
    const double dist = (q - start).norm();
    if (dist < best_d) {
      best_d = dist;
      best_i = i;
      best_q = q;
    }
  }
  if (best_d > route_max_deviation_) {return {};}
  // From the start straight to the next route point if that is free, else via the closest
  // point; then the rest of the route.
  std::vector<Eigen::Vector3d> out{start};
  if (!world.isSegmentFree(start, r[best_i + 1], check_resolution_)) {out.push_back(best_q);}
  out.insert(out.end(), r.begin() + static_cast<std::ptrdiff_t>(best_i) + 1, r.end());
  for (size_t i = 0; i + 1 < out.size(); ++i) {
    if (!world.isSegmentFree(out[i], out[i + 1], check_resolution_)) {return {};}
  }
  return out;
}

std::shared_ptr<const uav_nav_core::CollisionWorld> PlannerServer::world(
  const Eigen::Vector3d & start) const
{
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> snap;
  {
    std::lock_guard<std::mutex> lk(world_mutex_);
    snap = last_snapshot_;
  }
  if (obstacles_sub_ && timed_obstacles_) {
    auto w = std::make_shared<uav_nav_core::CollisionWorld>(snap, plan_box_);
    auto moving = obstacles_sub_->moving(
      now(), obstacles_timeout_, prediction_time_, obstacle_margin_, arrival_, start);
    if (const size_t n = moving.dropCovering(start, plan_box_)) {
      // No way out of an object the vehicle starts in: every plan would fail at once. The
      // controller's dodge and safety filter keep clear of it; the plan goes round the rest.
      RCLCPP_INFO(
        get_logger(), "Starting inside %zu moving object%s: left out of this plan", n,
        n > 1 ? "s" : "");
    }
    w->setMoving(std::move(moving));
    return w;
  }
  auto boxes = obstacles_sub_ ?
    obstacles_sub_->boxes(now(), obstacles_timeout_, prediction_time_, obstacle_margin_) :
    std::vector<Eigen::AlignedBox3d>{};
  return std::make_shared<const uav_nav_core::CollisionWorld>(snap, plan_box_, std::move(boxes));
}

bool PlannerServer::superseded() const
{
  std::lock_guard<std::mutex> lk(goal_mutex_);
  return stop_ || pending_ != nullptr;
}

void PlannerServer::worker()
{
  while (true) {
    std::shared_ptr<GoalHandle> gh;
    {
      std::unique_lock<std::mutex> lk(goal_mutex_);
      goal_cv_.wait(lk, [this]() {return stop_ || pending_;});
      if (stop_) {return;}
      gh = std::move(pending_);
    }
    busy_ = true;
    const auto goal = gh->get_goal();
    auto result = std::make_shared<ComputePath::Result>();
    const auto bad_frame = [this](const std::string & f) {return !f.empty() && f != map_frame_;};
    const Eigen::Vector3d start(goal->start.point.x, goal->start.point.y, goal->start.point.z);
    const Eigen::Vector3d target(goal->goal.point.x, goal->goal.point.y, goal->goal.point.z);
    if (!start.allFinite() || !target.allFinite() || bad_frame(goal->start.header.frame_id) ||
      bad_frame(goal->goal.header.frame_id))
    {
      result->error_code = ComputePath::Result::INVALID_REQUEST;
      result->error_msg = "start and goal must be finite and in " + map_frame_;
      gh->abort(result);
      recordOutcome(result->error_code, result->error_msg, Plan{});
      busy_ = false;
      continue;
    }
    const auto cancelled = [this, gh]() {return gh->is_canceling() || superseded();};
    // A request may raise the top of the planning volume, up to bounds.ceiling.
    const double top = goal->max_altitude > bounds_.max.z() ?
      std::min(goal->max_altitude, ceiling_) : bounds_.max.z();
    Plan p;
    try {
      p = plan(
        start, target, goal->solve_time > 0.0 ? goal->solve_time : solve_time_, cancelled, top);
    } catch (const std::exception & e) {
      p.error = ComputePath::Result::NO_LOCAL_PATH;
      p.error_msg = std::string("planner exception: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", p.error_msg.c_str());
    }
    if (!p.route.empty()) {route_pub_->publish(toPath(p.route));}
    result->route = toPath(p.route);
    result->path = toPath(p.path);
    result->final = p.final;
    result->route_time = p.route_time;
    result->local_time = p.local_time;
    if (gh->is_canceling()) {
      result->error_code = ComputePath::Result::CANCELED;
      result->error_msg = "canceled";
      gh->canceled(result);
    } else if (p.error == ComputePath::Result::NONE && superseded()) {
      // A newer goal is waiting: this path is stale, do not hand it out.
      result->error_code = ComputePath::Result::CANCELED;
      result->error_msg = "superseded by a newer goal";
      gh->abort(result);
    } else if (p.error != ComputePath::Result::NONE) {
      if (superseded()) {
        p.error = ComputePath::Result::CANCELED;
        p.error_msg = "superseded by a newer goal";
      }
      result->error_code = p.error;
      result->error_msg = p.error_msg;
      gh->abort(result);
    } else {
      path_pub_->publish(result->path);
      publishMarkers(p.path);
      gh->succeed(result);
    }
    recordOutcome(result->error_code, result->error_msg, p);
    busy_ = false;
  }
}

void PlannerServer::recordOutcome(uint16_t error, const std::string & msg, const Plan & p)
{
  std::lock_guard<std::mutex> lk(stats_mutex_);
  if (error == ComputePath::Result::NONE) {
    ++stats_.succeeded;
  } else if (error == ComputePath::Result::CANCELED) {
    ++stats_.canceled;
  } else {
    ++stats_.failed;
  }
  if (!p.route.empty()) {++(p.route_reused ? stats_.routes_reused : stats_.routes_planned);}
  stats_.raised_for_detour += p.raised;
  stats_.last_obstacles = p.obstacles;
  if (error != ComputePath::Result::CANCELED) {
    stats_.last_error = error;
    stats_.last_error_msg = msg;
    stats_.last_route_time = p.route_time;
    stats_.last_local_time = p.local_time;
  }
}

void PlannerServer::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  Stats st;
  {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    st = stats_;
  }
  const double map_age = last_map_time_ ? (now() - *last_map_time_).seconds() : -1.0;
  const bool active = get_current_state().id() ==
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  if (!active) {
    stat.summary(DiagnosticStatus::WARN, "inactive");
  } else if (!last_map_time_) {
    stat.summary(DiagnosticStatus::WARN, "no map received on " + (map_sub_ ? map_sub_->topic() : map_topic_));
  } else if (map_age > map_timeout_) {
    stat.summaryf(DiagnosticStatus::WARN, "no map for %.1f s: planning on an old map", map_age);
  } else if (st.last_error != ComputePath::Result::NONE) {
    stat.summary(DiagnosticStatus::WARN, "last plan failed: " + st.last_error_msg);
  } else {
    stat.summary(DiagnosticStatus::OK, busy_ ? "planning" : "ready");
  }
  stat.add("global planner", global_type_.empty() ? "(off)" : global_type_);
  stat.add("local planner", local_type_);
  stat.addf("map age [s]", "%.2f", map_age);
  stat.add("busy", busy_ ? "true" : "false");
  stat.addf("plans succeeded", "%zu", st.succeeded);
  stat.addf("plans failed", "%zu", st.failed);
  stat.addf("plans canceled or superseded", "%zu", st.canceled);
  stat.addf("routes planned / reused", "%zu / %zu", st.routes_planned, st.routes_reused);
  stat.addf("plans above bounds.max z", "%zu", st.raised_top);
  stat.addf("routes raised over a detour", "%zu", st.raised_for_detour);
  stat.addf("routes over a wall refused (top not seen)", "%zu", st.over_unseen);
  if (obstacles_sub_ && obstacles_sub_->enabled()) {
    stat.addf("moving objects in the last plan", "%zu", st.last_obstacles);
    stat.addf("moving-object messages", "%zu", obstacles_sub_->received());
  }
  stat.addf("last route time [s]", "%.3f", st.last_route_time);
  stat.addf("last local time [s]", "%.3f", st.last_local_time);
}

bool PlannerServer::unseenOverWall(
  const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & route,
  double top)
{
  const auto p = uav_nav_core::firstUnseenOverObstacle(
    world, route, bounds_.min.z(), top, check_resolution_, over_seen_fraction_);
  if (!p) {return false;}
  RCLCPP_INFO(
    get_logger(), "Not flying over the wall at [%.1f, %.1f]: its top is not seen up to %.1f m",
    p->x(), p->y(), p->z());
  std::lock_guard<std::mutex> lk(stats_mutex_);
  ++stats_.over_unseen;
  return true;
}

double PlannerServer::routeCost(const std::vector<Eigen::Vector3d> & r) const
{
  double c = 0.0;
  for (size_t i = 1; i < r.size(); ++i) {
    const double dz = r[i].z() - r[i - 1].z();
    c += (r[i] - r[i - 1]).norm() + (dz > 0.0 ? climb_weight_ * dz : -descent_weight_ * dz);
  }
  return c;
}

PlannerServer::Plan PlannerServer::plan(
  const Eigen::Vector3d & start_in, const Eigen::Vector3d & goal_in, double solve_time,
  const std::function<bool()> & cancelled, double top)
{
  Plan out;
  const auto w = world(start_in);
  out.obstacles = w->obstacles().size() + w->moving().objects.size();
  if (!w->hasMap()) {
    RCLCPP_WARN(get_logger(), "Map is empty (no lidar scan yet): planning in free space");
  }
  // Already above the volume (flying a route raised over a detour, after a climb): plan up to
  // the ceiling from where it is, rather than from a start clamped down into the volume.
  const double requested_top = top;
  bool raised_for_start = false;
  if (start_in.z() > top + 1e-6 && ceiling_ > top) {
    top = ceiling_;
    raised_for_start = true;
  }
  uav_nav_core::Bounds bounds = bounds_;
  bounds.max.z() = top;
  if (top > bounds_.max.z() + 1e-9) {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    ++stats_.raised_top;
  }
  if (out.obstacles > 0) {
    RCLCPP_INFO(get_logger(), "Planning around %zu moving object%s", out.obstacles, out.obstacles > 1 ? "s" : "");
  }
  const Eigen::Vector3d start = start_in.cwiseMax(bounds.min).cwiseMin(bounds.max);
  const Eigen::Vector3d goal = goal_in.cwiseMax(bounds.min).cwiseMin(bounds.max);
  const auto t_local = [&](std::chrono::steady_clock::time_point t0) {out.local_time = secondsSince(t0);};

  if (!use_global_) {
    const auto t0 = std::chrono::steady_clock::now();
    out.path = finish(*w, local_->plan(w, bounds, start, goal, solve_time, cancelled), bounds);
    t_local(t0);
    if (out.path.empty()) {
      out.error = cancelled() ? ComputePath::Result::CANCELED : ComputePath::Result::NO_LOCAL_PATH;
      out.error_msg = "local planner found no path to the goal";
    }
    return out;
  }

  // ---- global: route over the whole planning volume, or the last one while it is free ----
  const auto t0 = std::chrono::steady_clock::now();
  // A route planned in another volume is not the best one for this one, unless it was raised
  // on purpose for a detour (the next requests of the goal ask for the usual volume again).
  const bool cached_fits = std::abs(cached_top_ - top) < 1e-9 || (cached_raised_ && cached_top_ > top);
  if (reuse_route_ && cached_fits) {
    out.route = reuseRoute(*w, start, goal);
    if (!out.route.empty() && cached_top_ > top) {
      top = cached_top_;
      bounds.max.z() = top;
    }
  }
  out.route_reused = !out.route.empty();
  if (out.route_reused) {
    RCLCPP_INFO(
      get_logger(), "Route reused: %zu points, %.1f m left (%.1f ms check)", out.route.size(),
      uav_nav_core::polylineLength(out.route), 1e3 * secondsSince(t0));
  } else {
    out.route = global_->plan(*w, bounds, start, goal);
    if (raised_for_start && !out.route.empty() && unseenOverWall(*w, out.route, requested_top)) {
      // Not over a wall whose top is not seen: no higher than the vehicle is now.
      top = std::max(requested_top, std::min(start_in.z(), ceiling_));
      bounds.max.z() = top;
      out.route = global_->plan(*w, bounds, start, goal);
    }
    cached_raised_ = false;
    // A long detour (along a wall that is not mapped to its end yet, round a closed area):
    // see whether going over it, up to the ceiling, costs less.
    const double straight = (goal - start).norm();
    if (!out.route.empty() && raise_on_detour_ > 0.0 && ceiling_ > top + 1e-6 &&
      uav_nav_core::polylineLength(out.route) > raise_on_detour_ * straight + 2.0)
    {
      uav_nav_core::Bounds high = bounds;
      high.max.z() = ceiling_;
      auto over = global_->plan(*w, high, start, goal);
      if (!over.empty() && routeCost(over) < routeCost(out.route) &&
        !unseenOverWall(*w, over, top))
      {
        RCLCPP_INFO(
          get_logger(), "Route over: %.1f m up to %.1f m instead of %.1f m around",
          uav_nav_core::polylineLength(over), ceiling_, uav_nav_core::polylineLength(out.route));
        out.route = std::move(over);
        top = ceiling_;
        bounds = high;
        cached_raised_ = true;
        out.raised = true;
      }
    }
    cached_route_ = out.route;
    cached_goal_ = goal;
    cached_top_ = top;
  }
  out.route_time = secondsSince(t0);
  if (out.route.empty()) {
    out.error = ComputePath::Result::NO_ROUTE;
    out.error_msg = "no global route to the goal";
    return out;
  }

  // ---- local: path to the route point local.horizon ahead, in a window around that part
  // of the route ----
  const double route_len = uav_nav_core::polylineLength(out.route);
  out.final = route_len <= horizon_ + 1e-6;
  const auto part = uav_nav_core::truncate(out.route, out.final ? route_len : horizon_);
  const Eigen::Vector3d local_goal = part.back();
  Eigen::Vector3d lo = local_goal, hi = local_goal;
  for (const auto & p : part) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  uav_nav_core::Bounds window;
  window.min = (lo - Eigen::Vector3d::Constant(window_margin_)).cwiseMax(bounds.min);
  window.max = (hi + Eigen::Vector3d::Constant(window_margin_)).cwiseMin(bounds.max);
  window.min.z() = bounds.min.z();  // the full altitude band: the local plan may climb over things
  window.max.z() = bounds.max.z();
  RCLCPP_INFO(
    get_logger(), "Route %.1f m; local goal %.1f m ahead%s", route_len,
    out.final ? route_len : horizon_, out.final ? " (the goal)" : "");

  const auto t1 = std::chrono::steady_clock::now();
  std::vector<Eigen::Vector3d> path;
  if (direct_if_visible_ && w->isFree(start) &&
    w->isSegmentFree(start, local_goal, check_resolution_))
  {
    // Nothing between here and the local goal: the straight line is what the local planner would
    // converge to, so skip the solve.
    path = {start, local_goal};
    RCLCPP_INFO(
      get_logger(), "Local path: straight line to the local goal (%.2f m)", (local_goal - start).norm());
  } else {
    path = local_->plan(w, window, start, local_goal, solve_time, cancelled);
  }
  if (path.empty() && fallback_to_route_ && !cancelled()) {
    // The route itself is collision free for the planning box (A* moves and shortcuts are
    // checked), so fly it up to the local goal rather than giving up.
    path = part;
    RCLCPP_WARN(
      get_logger(), "Local planner found no path: following the global route (%.1f m)",
      uav_nav_core::polylineLength(part));
  }
  t_local(t1);
  if (path.empty()) {
    out.error = cancelled() ? ComputePath::Result::CANCELED : ComputePath::Result::NO_LOCAL_PATH;
    out.error_msg = "local planner found no path along the route";
    return out;
  }
  out.path = finish(*w, path, window);
  return out;
}

std::vector<Eigen::Vector3d> PlannerServer::finish(
  const uav_nav_core::CollisionWorld & world, const std::vector<Eigen::Vector3d> & path_in,
  const uav_nav_core::Bounds & bounds) const
{
  auto path = path_in;
  if (keep_clear_.distance > 0.0 && path.size() >= 2 && world.map() && world.map()->size() > 0) {
    // A distance field of the map around the path (at the voxel size), as far out as the
    // band looks.
    const auto t0 = std::chrono::steady_clock::now();
    const double half = 0.5 * std::min(world.boxSize().x(), world.boxSize().y());
    const double reach = keep_clear_.distance + half;
    Eigen::Vector3d lo = path.front(), hi = path.front();
    for (const auto & p : path) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    lo = (lo - Eigen::Vector3d::Constant(reach)).cwiseMax(bounds.min);
    hi = (hi + Eigen::Vector3d::Constant(reach)).cwiseMin(bounds.max);
    const uav_nav_core::DistanceField field(
      world.map().get(), world.obstacles(), lo, hi.cwiseMax(lo), world.map()->resolution(), reach);
    const double before = uav_nav_core::polylineLength(path);
    path = uav_nav_core::keepClear(world, field, path, bounds.min, bounds.max, keep_clear_);
    RCLCPP_INFO(
      get_logger(), "Kept clear: %.2f -> %.2f m, %zu points, %.1f ms", before,
      uav_nav_core::polylineLength(path), path.size(), 1e3 * secondsSince(t0));
  }
  // Arcs at the corners first: densifying first would leave them only half a waypoint
  // spacing of room.
  return uav_nav_core::densify(
    rounding_.max_radius > 0.0 ? uav_nav_core::roundCorners(world, path, rounding_) : path,
    waypoint_spacing_);
}

nav_msgs::msg::Path PlannerServer::toPath(const std::vector<Eigen::Vector3d> & pts) const
{
  nav_msgs::msg::Path path;
  path.header.frame_id = map_frame_;
  path.header.stamp = now();
  path.poses.reserve(pts.size());
  for (const auto & p : pts) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  return path;
}

void PlannerServer::publishMarkers(const std::vector<Eigen::Vector3d> & pts)
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  visualization_msgs::msg::Marker spheres;
  spheres.header.frame_id = map_frame_;
  spheres.header.stamp = now();
  spheres.ns = "waypoints";
  spheres.id = 0;
  spheres.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  spheres.action = visualization_msgs::msg::Marker::ADD;
  spheres.pose.orientation.w = 1.0;
  spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.25;
  spheres.color.g = 0.8f;
  spheres.color.a = 0.8f;
  for (const auto & p : pts) {
    geometry_msgs::msg::Point q;
    q.x = p.x();
    q.y = p.y();
    q.z = p.z();
    spheres.points.push_back(q);
  }
  auto line = spheres;
  line.ns = "path";
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.scale.x = 0.05;
  line.color.r = 0.2f;
  markers.markers.push_back(spheres);
  markers.markers.push_back(line);
  marker_pub_->publish(markers);
}

}  // namespace uav_planner_server

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_planner_server::PlannerServer)
