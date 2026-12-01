#include "uav_map_server/map_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include <Eigen/Geometry>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/create_timer_ros.hpp>

using namespace std::chrono_literals;

namespace uav_map_server
{

MapServer::MapServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("map_server", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::string>("topics.cloud", "/lidar/points");
  // More clouds mapped the same way (the front depth camera's), any frame with a tf.
  declare_parameter<std::vector<std::string>>("topics.extra_clouds", std::vector<std::string>{});
  declare_parameter<std::string>("topics.map", "voxel_map");
  declare_parameter<std::string>("topics.map_updates", "voxel_map_updates");
  declare_parameter<double>("updates.keyframe_period", 5.0);
  declare_parameter<bool>("updates.seen_layer", true);
  declare_parameter<double>("forget.radius", 0.0);   // 0: keep everything
  declare_parameter<double>("forget.period", 2.0);
  declare_parameter<std::string>("dynamic_obstacles.topic", "");  // e.g. dynamic_obstacles
  declare_parameter<double>("dynamic_obstacles.clear_margin", 0.1);
  declare_parameter<std::string>("map_file", "");
  declare_parameter<double>("resolution", 0.2);
  declare_parameter<double>("max_range", 15.0);
  declare_parameter<double>("min_z", 0.3);
  declare_parameter<double>("max_z", 6.0);
  declare_parameter<double>("sensor_model.hit", 0.7);
  declare_parameter<double>("sensor_model.miss", 0.4);
  declare_parameter<double>("sensor_model.min", 0.12);
  declare_parameter<double>("sensor_model.max", 0.97);
  declare_parameter<bool>("exact_rays", true);
  declare_parameter<double>("unsee_below_new", 2.0);
  declare_parameter<double>("unsee_max_range", 5.0);
  declare_parameter<double>("republish_period", 1.0);
  declare_parameter<double>("markers.publish_rate_hz", 2.0);
  declare_parameter<double>("markers.max_z", 5.0);
  declare_parameter<double>("diagnostics.scan_timeout", 1.0);
  declare_parameter<double>("no_return.range", 0.0);  // 0: off
  declare_parameter<std::vector<double>>("no_return.horizontal_fov", {-3.14159265358979, 3.14159265358979});
  declare_parameter<std::vector<double>>("no_return.vertical_fov", {-0.2618, 0.2618});
  declare_parameter<double>("no_return.max_error", 0.035);
}

MapServer::~MapServer() = default;

MapServer::CallbackReturn MapServer::on_configure(const rclcpp_lifecycle::State &)
{
  map_frame_ = get_parameter("map_frame").as_string();
  cloud_topic_ = get_parameter("topics.cloud").as_string();
  extra_cloud_topics_.clear();
  const auto extra_topics = get_parameter("topics.extra_clouds").as_string_array();
  for (const auto & topic : extra_topics) {
    if (!topic.empty()) {extra_cloud_topics_.push_back(topic);}
  }
  map_topic_ = get_parameter("topics.map").as_string();
  updates_topic_ = get_parameter("topics.map_updates").as_string();
  keyframe_period_ = get_parameter("updates.keyframe_period").as_double();
  updates_seen_ = get_parameter("updates.seen_layer").as_bool();
  forget_radius_ = get_parameter("forget.radius").as_double();
  forget_period_ = get_parameter("forget.period").as_double();
  obstacles_topic_ = get_parameter("dynamic_obstacles.topic").as_string();
  clear_margin_ = get_parameter("dynamic_obstacles.clear_margin").as_double();
  map_file_ = get_parameter("map_file").as_string();
  map_options_.resolution = get_parameter("resolution").as_double();
  map_options_.max_range = get_parameter("max_range").as_double();
  map_options_.min_z = get_parameter("min_z").as_double();
  map_options_.max_z = get_parameter("max_z").as_double();
  map_options_.prob_hit = get_parameter("sensor_model.hit").as_double();
  map_options_.prob_miss = get_parameter("sensor_model.miss").as_double();
  map_options_.clamp_min = get_parameter("sensor_model.min").as_double();
  map_options_.clamp_max = get_parameter("sensor_model.max").as_double();
  map_options_.exact_rays = get_parameter("exact_rays").as_bool();
  map_options_.unsee_below_new = std::max(0.0, get_parameter("unsee_below_new").as_double());
  map_options_.unsee_max_range = std::max(0.0, get_parameter("unsee_max_range").as_double());
  republish_period_ = get_parameter("republish_period").as_double();
  scan_timeout_ = get_parameter("diagnostics.scan_timeout").as_double();
  const double marker_rate = get_parameter("markers.publish_rate_hz").as_double();
  marker_period_ = marker_rate > 0.0 ? 1.0 / marker_rate : 0.0;
  marker_max_z_ = get_parameter("markers.max_z").as_double();
  no_return_range_ = std::max(0.0, get_parameter("no_return.range").as_double());
  no_return_max_error_ = get_parameter("no_return.max_error").as_double();
  {
    const auto h = get_parameter("no_return.horizontal_fov").as_double_array();
    const auto v = get_parameter("no_return.vertical_fov").as_double_array();
    if (h.size() != 2 || v.size() != 2) {
      RCLCPP_ERROR(get_logger(), "no_return.horizontal_fov and vertical_fov need [min, max]");
      return CallbackReturn::FAILURE;
    }
    lidar_geometry_ = {h[0], h[1], v[0], v[1]};
  }
  if (!(map_options_.resolution > 0.0)) {
    RCLCPP_ERROR(get_logger(), "resolution must be > 0");
    return CallbackReturn::FAILURE;
  }

  map_ = std::make_unique<uav_nav_core::OccupancyMap>(map_options_);
  if (!map_file_.empty()) {
    try {
      map_->load(map_file_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Cannot load map_file: %s", e.what());
      map_.reset();
      return CallbackReturn::FAILURE;
    }
  }
  last_snapshot_ = map_->snapshot();
  if (!map_file_.empty()) {
    RCLCPP_INFO(
      get_logger(), "Loaded %s: %zu occupied voxels", map_file_.c_str(), last_snapshot_->size());
  }

  // A plain rclcpp publisher: LifecyclePublisher has no type-adapted publish(unique_ptr).
  // publishMap() only runs while active.
  map_pub_ = rclcpp::create_publisher<uav_nav_core::VoxelMap>(
    *this, map_topic_, uav_nav_core::voxelMapQoS());
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "~/occupied_voxels", rclcpp::QoS(1).transient_local());
  updates_pub_ = create_publisher<uav_nav_msgs::msg::VoxelMapUpdate>(
    updates_topic_, uav_nav_core::voxelMapUpdateQoS());
  save_srv_ = create_service<uav_nav_msgs::srv::SaveMap>(
    "~/save_map",
    [this](const std::shared_ptr<uav_nav_msgs::srv::SaveMap::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::SaveMap::Response> res) {saveMap(req, res);});
  load_srv_ = create_service<uav_nav_msgs::srv::LoadMap>(
    "~/load_map",
    [this](const std::shared_ptr<uav_nav_msgs::srv::LoadMap::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::LoadMap::Response> res) {loadMap(req, res);});
  reset_srv_ = create_service<std_srvs::srv::Empty>(
    "~/reset_map",
    [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>) {resetMap();});

  // Its waitForTransform (the message filters') cannot throw when the buffer is cleared
  // by a jump back in sim time.
  tf_buffer_ = std::make_shared<uav_nav_core::TfBuffer>(
    get_clock(), std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  char forget[32] = "(never)";
  if (forget_radius_ > 0.0) {std::snprintf(forget, sizeof(forget), "%.0f m", forget_radius_);}
  RCLCPP_INFO(
    get_logger(), "Configured: %.2f m voxels, %s rays, cloud %s -> %s, forget beyond %s, "
    "moving objects cleared from %s", map_options_.resolution,
    map_options_.exact_rays ? "exact" : "approximate",
    (cloud_topic_ + (extra_cloud_topics_.empty() ? std::string() : " + " + std::to_string(extra_cloud_topics_.size()) + " more")).c_str(),
    map_topic_.c_str(),
    forget, obstacles_topic_.empty() ? "(off)" : obstacles_topic_.c_str());
  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("none");
  diagnostics_->add("map", this, &MapServer::diagnose);
  return CallbackReturn::SUCCESS;
}

MapServer::CallbackReturn MapServer::on_activate(const rclcpp_lifecycle::State &)
{
  marker_pub_->on_activate();
  updates_pub_->on_activate();
  active_ = true;
  // Scans are held back until map_frame -> cloud frame is known at their stamp.
  clouds_.clear();
  std::vector<std::string> topics{cloud_topic_};
  topics.insert(topics.end(), extra_cloud_topics_.begin(), extra_cloud_topics_.end());
  for (size_t i = 0; i < topics.size(); ++i) {
    const auto & topic = topics[i];
    // Only the lidar's cloud (the first) has rays without a return to clear along.
    const bool lidar = i == 0;
    CloudInput in;
    in.sub = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>();
    in.sub->subscribe(this, topic, rclcpp::SensorDataQoS());
    in.sub->registerCallback(
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr &) {++diag_received_;});
    in.filter = std::make_shared<CloudFilter>(
      *in.sub, *tf_buffer_, map_frame_, 5, get_node_logging_interface(),
      get_node_clock_interface(), 1s);
    in.filter->registerCallback(
      [this, lidar](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg) {
        cloudCallback(msg, lidar);
      });
    clouds_.push_back(std::move(in));
  }
  if (republish_period_ > 0.0) {
    // Without scans (lidar off, map just reset) subscribers still get a map regularly.
    republish_timer_ = create_wall_timer(
      std::chrono::duration<double>(republish_period_), [this]() {
        std::lock_guard<std::recursive_mutex> lock(map_mutex_);
        if (!published_since_tick_) {publishMap(now(), true);}
        published_since_tick_ = false;
      });
  }
  if (keyframe_period_ > 0.0) {
    // Lets late subscribers of the updates (and recordings) start from a whole map.
    keyframe_timer_ = create_wall_timer(
      std::chrono::duration<double>(keyframe_period_), [this]() {
        std::lock_guard<std::recursive_mutex> lock(map_mutex_);
        publishUpdate(now(), true);
      });
  }
  if (forget_radius_ > 0.0 && forget_period_ > 0.0) {
    forget_timer_ = create_wall_timer(
      std::chrono::duration<double>(forget_period_), [this]() {forgetFar();});
  }
  if (!obstacles_topic_.empty()) {
    obstacles_sub_ = create_subscription<uav_nav_msgs::msg::DynamicObstacleArray>(
      obstacles_topic_, rclcpp::QoS(5),
      [this](const uav_nav_msgs::msg::DynamicObstacleArray & m) {obstaclesCallback(m);});
  }
  publishMap(now(), true);
  return CallbackReturn::SUCCESS;
}

MapServer::CallbackReturn MapServer::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  republish_timer_.reset();
  keyframe_timer_.reset();
  forget_timer_.reset();
  obstacles_sub_.reset();
  for (auto & in : clouds_) {in.filter.reset();}
  clouds_.clear();
  marker_pub_->on_deactivate();
  updates_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

MapServer::CallbackReturn MapServer::on_cleanup(const rclcpp_lifecycle::State &)
{
  diagnostics_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  reset_srv_.reset();
  save_srv_.reset();
  load_srv_.reset();
  marker_pub_.reset();
  updates_pub_.reset();
  map_pub_.reset();
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  last_marker_snapshot_.reset();
  last_snapshot_.reset();
  map_.reset();
  last_marker_publish_.reset();
  return CallbackReturn::SUCCESS;
}

MapServer::CallbackReturn MapServer::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (active_) {on_deactivate(state);}
  return on_cleanup(state);
}

void MapServer::cloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg, bool lidar)
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  if (!active_ || !map_) {return;}
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, msg->header.stamp);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping scan: %s", e.what());
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();

  const auto & tr = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  const Eigen::Matrix3d rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
  const Eigen::Vector3d origin(tr.x, tr.y, tr.z);

  cloud_points_.clear();
  cloud_points_.reserve(static_cast<size_t>(msg->width) * msg->height);
  sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {continue;}
    cloud_points_.push_back(rot * Eigen::Vector3d(*x, *y, *z) + origin);
  }
  free_ends_.clear();
  if (lidar && no_return_range_ > 0.0) {
    // Rays with nothing within the lidar's range: free space up to no_return.range.
    const auto rays = findNoReturnRays(*msg, lidar_geometry_);
    if (rays.checked > 0 && rays.max_error > no_return_max_error_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "Not clearing along rays without a return: the "
        "cloud's returns are up to %.1f deg off the rays no_return.horizontal_fov / "
        "vertical_fov give (%zu x %zu cloud)", rays.max_error * 180.0 / M_PI,
        static_cast<size_t>(msg->height), static_cast<size_t>(msg->width));
      ++diag_no_return_rejected_;
    } else {
      free_ends_.reserve(rays.far.size());
      for (const auto & d : rays.far) {free_ends_.push_back(origin + rot * d * no_return_range_);}
      diag_no_return_rays_ += rays.far.size();
    }
  }
  map_->insert(cloud_points_, origin, free_ends_);
  last_origin_ = origin;
  const auto t1 = std::chrono::steady_clock::now();
  publishMap(msg->header.stamp);
  const auto t2 = std::chrono::steady_clock::now();

  const double insert_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  const double publish_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
  insert_ms_sum_ += insert_ms;
  snapshot_ms_sum_ += publish_ms;
  diag_insert_ms_ += insert_ms;
  diag_publish_ms_ += publish_ms;
  ++diag_inserted_;
  last_scan_time_ = now();
  ++scans_since_log_;
  ++scans_total_;
  if (scans_since_log_ >= 100) {
    const double n = static_cast<double>(scans_since_log_);
    RCLCPP_INFO(
      get_logger(), "Map: %zu scans, %zu occupied voxels, %.2f MB; per scan %.2f ms insert + "
      "%.2f ms snapshot and publish (%zu intra-process / %zu total subscribers), %zu voxels "
      "unseen under new obstacles", scans_total_,
      last_snapshot_->size(), static_cast<double>(map_->memoryUsage()) / (1024.0 * 1024.0),
      insert_ms_sum_ / n, snapshot_ms_sum_ / n, map_pub_->get_intra_process_subscription_count(),
      map_pub_->get_subscription_count(), map_->unseenBelowNew());
    insert_ms_sum_ = snapshot_ms_sum_ = 0.0;
    scans_since_log_ = 0;
  }
}

void MapServer::publishMap(const rclcpp::Time & stamp, bool force)
{
  if (!active_ || !map_) {return;}
  // Incremental: only the chunks the last scans changed are rebuilt.
  const auto snap = map_->snapshot(&delta_);
  const bool changed = snap != last_snapshot_;
  last_snapshot_ = snap;
  if (changed || force) {
    auto msg = std::make_unique<uav_nav_core::VoxelMap>();
    msg->header.frame_id = map_frame_;
    msg->header.stamp = stamp;
    msg->snapshot = last_snapshot_;
    map_pub_->publish(std::move(msg));
    published_since_tick_ = true;
  }
  if (changed || keyframe_pending_) {publishUpdate(stamp, keyframe_pending_);}

  const auto t = now();
  const size_t marker_subs = marker_pub_->get_subscription_count();
  if (marker_period_ > 0.0 && marker_subs > 0 &&
    (last_snapshot_ != last_marker_snapshot_ || marker_subs > last_marker_subs_) &&
    (!last_marker_publish_ || (t - *last_marker_publish_).seconds() >= marker_period_))
  {
    last_marker_publish_ = t;
    last_marker_snapshot_ = last_snapshot_;
    publishMarkers(*last_snapshot_, t);
  }
  last_marker_subs_ = marker_subs;
}

void MapServer::publishUpdate(const rclcpp::Time & stamp, bool keyframe)
{
  if (!active_ || !updates_pub_ || !last_snapshot_) {return;}
  const size_t subs = updates_pub_->get_subscription_count();
  if (subs == 0) {
    last_update_subs_ = 0;
    return;
  }
  // A new subscriber knows nothing yet: give it the whole map.
  keyframe = keyframe || keyframe_pending_ || subs > last_update_subs_;
  last_update_subs_ = subs;
  keyframe_pending_ = false;
  uav_nav_msgs::msg::VoxelMapUpdate msg;
  msg.header.frame_id = map_frame_;
  msg.header.stamp = stamp;
  msg.resolution = last_snapshot_->resolution();
  msg.sequence = ++update_sequence_;
  msg.keyframe = keyframe;
  if (keyframe) {
    uav_nav_core::toCells(last_snapshot_->voxels(), msg.added);
    if (updates_seen_) {
      uav_nav_core::toSeenChunks(
        uav_nav_core::seenChunks(*last_snapshot_), msg.seen_keys, msg.seen_words);
    }
  } else {
    uav_nav_core::toCells(delta_.added, msg.added);
    uav_nav_core::toCells(delta_.removed, msg.removed);
    if (updates_seen_) {uav_nav_core::toSeenChunks(delta_.seen, msg.seen_keys, msg.seen_words);}
  }
  updates_pub_->publish(msg);
}

void MapServer::publishMarkers(
  const uav_nav_core::OccupancySnapshot & snap, const rclcpp::Time & stamp)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = map_frame_;
  m.header.stamp = stamp;
  m.ns = "occupied";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::CUBE_LIST;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  const double res = snap.resolution();
  m.scale.x = m.scale.y = m.scale.z = res;
  m.points.reserve(snap.size());
  m.colors.reserve(snap.size());
  // Colour by height, like octomap_server's height map: blue (low) -> red (high).
  const double z_lo = map_options_.min_z, z_hi = marker_max_z_;
  for (const auto & c : snap.voxels()) {
    geometry_msgs::msg::Point p;
    p.x = (c.x + 0.5) * res;
    p.y = (c.y + 0.5) * res;
    p.z = (c.z + 0.5) * res;
    m.points.push_back(p);
    const double h = std::clamp((p.z - z_lo) / std::max(z_hi - z_lo, 1e-3), 0.0, 1.0);
    std_msgs::msg::ColorRGBA col;
    col.r = static_cast<float>(std::clamp(2.0 * h - 0.5, 0.0, 1.0));
    col.g = static_cast<float>(1.0 - std::abs(2.0 * h - 1.0));
    col.b = static_cast<float>(std::clamp(1.5 - 2.0 * h, 0.0, 1.0));
    col.a = 1.0f;
    m.colors.push_back(col);
  }
  if (m.points.empty()) {m.action = visualization_msgs::msg::Marker::DELETE;}
  visualization_msgs::msg::MarkerArray arr;
  arr.markers.push_back(std::move(m));
  marker_pub_->publish(arr);
}

void MapServer::resetMap()
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  if (!map_) {return;}
  map_->reset();
  std::string restored;
  if (!map_file_.empty()) {
    // Back to the known map, not to nothing.
    try {
      map_->load(map_file_);
      restored = " to " + map_file_;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Cannot reload map_file, map left empty: %s", e.what());
    }
  }
  last_marker_publish_.reset();
  keyframe_pending_ = true;
  publishMap(now(), true);
  RCLCPP_INFO(get_logger(), "Map reset%s", restored.c_str());
}

void MapServer::forgetFar()
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  if (!active_ || !map_ || !last_origin_) {return;}
  const size_t n = map_->forget(*last_origin_, forget_radius_);
  if (n == 0) {return;}
  forgotten_total_ += n;
  RCLCPP_INFO(
    get_logger(), "Forgot %zu voxels farther than %.0f m (map now %.2f MB)", n, forget_radius_,
    static_cast<double>(map_->memoryUsage()) / (1024.0 * 1024.0));
  publishMap(now());
}

void MapServer::obstaclesCallback(const uav_nav_msgs::msg::DynamicObstacleArray & msg)
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  if (!active_ || !map_) {return;}
  ++obstacle_msgs_;
  if (!msg.header.frame_id.empty() && msg.header.frame_id != map_frame_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000, "Moving objects are in '%s', the map in '%s': ignored",
      msg.header.frame_id.c_str(), map_frame_.c_str());
    return;
  }
  // Cleared now, mapped again by the next scan where the space is really occupied (one hit
  // is enough from unknown); the snapshot follows with the next scan.
  const Eigen::Vector3d m = Eigen::Vector3d::Constant(std::max(clear_margin_, 0.0));
  for (const auto & o : msg.obstacles) {
    const Eigen::Vector3d c(o.position.x, o.position.y, o.position.z);
    const Eigen::Vector3d half(0.5 * std::abs(o.size.x), 0.5 * std::abs(o.size.y), 0.5 * std::abs(o.size.z));
    Eigen::Vector3d lo = (c - half).cwiseMin(Eigen::Vector3d(o.trail_min.x, o.trail_min.y, o.trail_min.z));
    Eigen::Vector3d hi = (c + half).cwiseMax(Eigen::Vector3d(o.trail_max.x, o.trail_max.y, o.trail_max.z));
    cleared_total_ += map_->clearBox(lo - m, hi + m);
  }
}

void MapServer::saveMap(
  const std::shared_ptr<uav_nav_msgs::srv::SaveMap::Request> req,
  std::shared_ptr<uav_nav_msgs::srv::SaveMap::Response> res)
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  const std::string file = req->filename.empty() ? map_file_ : req->filename;
  if (!map_ || file.empty()) {
    res->success = false;
    res->message = map_ ? "no filename given and no map_file set" : "map server not configured";
    return;
  }
  try {
    map_->save(file);
    res->success = true;
    res->message = "saved " + std::to_string(last_snapshot_ ? last_snapshot_->size() : 0) +
      " occupied voxels (and the free space) to " + file;
    RCLCPP_INFO(get_logger(), "Map %s", res->message.c_str());
  } catch (const std::exception & e) {
    res->success = false;
    res->message = e.what();
    RCLCPP_ERROR(get_logger(), "Cannot save the map: %s", e.what());
  }
}

void MapServer::loadMap(
  const std::shared_ptr<uav_nav_msgs::srv::LoadMap::Request> req,
  std::shared_ptr<uav_nav_msgs::srv::LoadMap::Response> res)
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  const std::string file = req->filename.empty() ? map_file_ : req->filename;
  if (!map_ || file.empty()) {
    res->success = false;
    res->message = map_ ? "no filename given and no map_file set" : "map server not configured";
    return;
  }
  try {
    map_->load(file);  // leaves the current map as it is if the file is unusable
  } catch (const std::exception & e) {
    res->success = false;
    res->message = e.what();
    RCLCPP_ERROR(get_logger(), "Cannot load the map: %s", e.what());
    return;
  }
  keyframe_pending_ = true;
  last_marker_publish_.reset();
  publishMap(now(), true);
  if (!active_) {last_snapshot_ = map_->snapshot();}
  res->success = true;
  res->occupied_voxels = last_snapshot_->size();
  res->message = "loaded " + std::to_string(res->occupied_voxels) + " occupied voxels from " + file;
  RCLCPP_INFO(get_logger(), "Map %s", res->message.c_str());
}

void MapServer::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  std::lock_guard<std::recursive_mutex> lock(map_mutex_);
  using diagnostic_msgs::msg::DiagnosticStatus;
  const rclcpp::Time t = now();
  const double period = last_diag_time_ ? (t - *last_diag_time_).seconds() : 0.0;
  last_diag_time_ = t;
  const double scan_age = last_scan_time_ ? (t - *last_scan_time_).seconds() : -1.0;
  const size_t dropped = diag_received_ > diag_inserted_ ? diag_received_ - diag_inserted_ : 0;

  if (!active_) {
    stat.summary(DiagnosticStatus::WARN, "inactive");
  } else if (!last_scan_time_) {
    stat.summary(
      DiagnosticStatus::WARN, diag_received_ ? "scans arrive but none was inserted (no transform "
      "to " + map_frame_ + "?)" : "no scan received on " + cloud_topic_);
  } else if (scan_age > scan_timeout_) {
    stat.summaryf(DiagnosticStatus::WARN, "no scan inserted for %.1f s", scan_age);
  } else if (diag_inserted_ == 0 && dropped > 0) {
    stat.summary(DiagnosticStatus::ERROR, "all scans dropped: no transform to " + map_frame_);
  } else {
    stat.summary(DiagnosticStatus::OK, "mapping");
  }

  stat.add("cloud topic", cloud_topic_);
  for (const auto & topic : extra_cloud_topics_) {stat.add("extra cloud topic", topic);}
  if (!map_file_.empty()) {stat.add("map file", map_file_);}
  if (updates_pub_) {stat.addf("update subscribers", "%zu", updates_pub_->get_subscription_count());}
  stat.addf("scan rate [Hz]", "%.1f", period > 0.0 ? diag_inserted_ / period : 0.0);
  stat.addf("scans dropped", "%zu", dropped);
  stat.addf("last scan age [s]", "%.2f", scan_age);
  stat.addf("scans inserted (total)", "%zu", scans_total_);
  if (last_snapshot_) {
    stat.addf("occupied voxels", "%zu", last_snapshot_->size());
    stat.addf("seen chunks (8^3 voxels)", "%zu", last_snapshot_->seenChunkCount());
  }
  stat.addf("voxels forgotten (total)", "%zu", forgotten_total_);
  if (map_) {stat.addf("voxels unseen under new obstacles (total)", "%zu", map_->unseenBelowNew());}
  if (!obstacles_topic_.empty()) {
    stat.addf("moving-object messages", "%zu", obstacle_msgs_);
    stat.addf("voxels cleared under moving objects (total)", "%zu", cleared_total_);
  }
  if (map_) {
    stat.addf("memory [MB]", "%.2f", static_cast<double>(map_->memoryUsage()) / (1024.0 * 1024.0));
  }
  if (no_return_range_ > 0.0) {
    stat.addf(
      "rays without a return cleared [per scan]", "%.0f",
      diag_inserted_ > 0 ? static_cast<double>(diag_no_return_rays_) / diag_inserted_ : 0.0);
    stat.addf("scans whose lidar geometry did not match", "%zu", diag_no_return_rejected_);
  }
  if (diag_inserted_ > 0) {
    stat.addf("insert [ms/scan]", "%.2f", diag_insert_ms_ / diag_inserted_);
    stat.addf("snapshot + publish [ms/scan]", "%.2f", diag_publish_ms_ / diag_inserted_);
  }
  if (map_pub_) {
    stat.addf(
      "map subscribers (intra-process / total)", "%zu / %zu",
      map_pub_->get_intra_process_subscription_count(), map_pub_->get_subscription_count());
  }
  diag_received_ = diag_inserted_ = 0;
  diag_no_return_rays_ = diag_no_return_rejected_ = 0;
  diag_insert_ms_ = diag_publish_ms_ = 0.0;
}

}  // namespace uav_map_server

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_map_server::MapServer)
