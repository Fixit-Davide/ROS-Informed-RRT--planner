#include "uav_perception/perception_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include <Eigen/Geometry>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/create_timer_ros.hpp>

using namespace std::chrono_literals;

namespace uav_perception
{

PerceptionNode::PerceptionNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("perception", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::string>("topics.cloud", "/lidar/points");
  declare_parameter<std::string>("topics.static_cloud", "static_points");
  // More clouds (the front depth camera's): moving objects removed, the rest to static_cloud.
  declare_parameter<std::vector<std::string>>("topics.extra_clouds", std::vector<std::string>{});
  declare_parameter<double>("extra_clouds_margin", 0.2);  // [m] around moving objects' boxes
  declare_parameter<std::string>("topics.obstacles", "dynamic_obstacles");
  declare_parameter<std::string>("topics.map", "voxel_map");
  declare_parameter<std::string>("topics.map_updates", "voxel_map_updates");
  declare_parameter<std::string>("map_source", "full");
  declare_parameter<double>("min_z", 0.3);
  declare_parameter<double>("max_z", 6.0);
  declare_parameter<double>("max_range", 30.0);
  declare_parameter<bool>("markers", true);
  const TrackerOptions d;
  declare_parameter<double>("tracker.cluster_resolution", d.cluster_resolution);
  declare_parameter<int>("tracker.min_points", static_cast<int>(d.min_points));
  declare_parameter<double>("tracker.max_size_xy", d.max_size_xy);
  declare_parameter<double>("tracker.min_size_xy", d.min_size_xy);
  declare_parameter<double>("tracker.max_size_z", d.max_size_z);
  declare_parameter<double>("tracker.gate", d.gate);
  declare_parameter<double>("tracker.max_speed", d.max_speed);
  declare_parameter<double>("tracker.alpha", d.alpha);
  declare_parameter<double>("tracker.beta", d.beta);
  declare_parameter<int>("tracker.confirm_hits", d.confirm_hits);
  declare_parameter<int>("tracker.confirm_votes", d.confirm_votes);
  declare_parameter<double>("tracker.min_speed", d.min_speed);
  declare_parameter<double>("tracker.min_displacement", d.min_displacement);
  declare_parameter<double>("tracker.min_free_fraction", d.min_free_fraction);
  declare_parameter<double>("tracker.map_lag", d.map_lag);
  declare_parameter<double>("tracker.structure_margin", d.structure_margin);
  declare_parameter<double>("tracker.max_missed_time", d.max_missed_time);
  declare_parameter<double>("tracker.coast_time", d.coast_time);
  declare_parameter<double>("tracker.hidden_coast_time", d.hidden_coast_time);
  declare_parameter<double>("tracker.fov_down", d.fov_down);
  declare_parameter<double>("tracker.partial_view_fraction", d.partial_view_fraction);
  declare_parameter<double>("tracker.max_accel", d.max_accel);
  declare_parameter<double>("coast_growth", 0.5);
  declare_parameter<double>("steady.max_turn_rate", 0.6);      // [rad/s]
  declare_parameter<double>("steady.max_vertical_speed", 0.8);  // [m/s]
  declare_parameter<double>("tracker.trail_time", d.trail_time);
  declare_parameter<double>("tracker.ground_z", d.ground_z);
  declare_parameter<double>("tracker.floating_clearance", d.floating_clearance);
  declare_parameter<double>("tracker.view_margin", d.view_margin);
  declare_parameter<int>("tracker.floating_confirm", d.floating_confirm);
  // A tracker of its own on the extra clouds (the front depth camera): the tracker.* options,
  // with the camera's lower field-of-view edge, on every stride-th pixel.
  declare_parameter<bool>("camera_tracking.enabled", true);
  declare_parameter<int>("camera_tracking.stride", 4);
  declare_parameter<double>("camera_tracking.fov_down", 0.567);  // [rad] half the vertical FOV
  // [m] a camera track whose box is this close to a lidar track's is the same object
  declare_parameter<double>("camera_tracking.duplicate_margin", 0.3);
}

PerceptionNode::~PerceptionNode() = default;

PerceptionNode::CallbackReturn PerceptionNode::on_configure(const rclcpp_lifecycle::State &)
{
  map_frame_ = get_parameter("map_frame").as_string();
  cloud_topic_ = get_parameter("topics.cloud").as_string();
  static_topic_ = get_parameter("topics.static_cloud").as_string();
  extra_cloud_topics_.clear();
  const auto extra_topics = get_parameter("topics.extra_clouds").as_string_array();
  for (const auto & topic : extra_topics) {
    if (!topic.empty()) {extra_cloud_topics_.push_back(topic);}
  }
  extra_margin_ = get_parameter("extra_clouds_margin").as_double();
  obstacles_topic_ = get_parameter("topics.obstacles").as_string();
  map_topic_ = get_parameter("topics.map").as_string();
  map_updates_topic_ = get_parameter("topics.map_updates").as_string();
  map_source_ = get_parameter("map_source").as_string();
  min_z_ = get_parameter("min_z").as_double();
  max_z_ = get_parameter("max_z").as_double();
  max_range_ = get_parameter("max_range").as_double();
  markers_ = get_parameter("markers").as_bool();
  auto & o = tracker_options_;
  o.cluster_resolution = get_parameter("tracker.cluster_resolution").as_double();
  o.min_points = static_cast<size_t>(std::max<int64_t>(1, get_parameter("tracker.min_points").as_int()));
  o.max_size_xy = get_parameter("tracker.max_size_xy").as_double();
  o.min_size_xy = get_parameter("tracker.min_size_xy").as_double();
  o.max_size_z = get_parameter("tracker.max_size_z").as_double();
  o.gate = get_parameter("tracker.gate").as_double();
  o.max_speed = get_parameter("tracker.max_speed").as_double();
  o.alpha = get_parameter("tracker.alpha").as_double();
  o.beta = get_parameter("tracker.beta").as_double();
  o.confirm_hits = static_cast<int>(get_parameter("tracker.confirm_hits").as_int());
  o.confirm_votes = static_cast<int>(get_parameter("tracker.confirm_votes").as_int());
  o.min_speed = get_parameter("tracker.min_speed").as_double();
  o.min_displacement = get_parameter("tracker.min_displacement").as_double();
  o.min_free_fraction = get_parameter("tracker.min_free_fraction").as_double();
  o.map_lag = get_parameter("tracker.map_lag").as_double();
  o.structure_margin = get_parameter("tracker.structure_margin").as_double();
  o.max_missed_time = get_parameter("tracker.max_missed_time").as_double();
  o.coast_time = get_parameter("tracker.coast_time").as_double();
  o.hidden_coast_time = get_parameter("tracker.hidden_coast_time").as_double();
  o.fov_down = get_parameter("tracker.fov_down").as_double();
  o.partial_view_fraction = get_parameter("tracker.partial_view_fraction").as_double();
  o.max_accel = get_parameter("tracker.max_accel").as_double();
  coast_growth_ = get_parameter("coast_growth").as_double();
  max_turn_rate_ = get_parameter("steady.max_turn_rate").as_double();
  max_vertical_speed_ = get_parameter("steady.max_vertical_speed").as_double();
  o.trail_time = get_parameter("tracker.trail_time").as_double();
  o.ground_z = get_parameter("tracker.ground_z").as_double();
  o.floating_clearance = get_parameter("tracker.floating_clearance").as_double();
  o.view_margin = get_parameter("tracker.view_margin").as_double();
  o.floating_confirm = static_cast<int>(get_parameter("tracker.floating_confirm").as_int());
  if (!(o.cluster_resolution > 0.0) || !(o.gate > 0.0) || !(o.alpha > 0.0 && o.alpha <= 1.0) ||
    !(o.beta >= 0.0))
  {
    RCLCPP_ERROR(get_logger(), "tracker.cluster_resolution and .gate must be > 0, .alpha in (0, 1]");
    return CallbackReturn::FAILURE;
  }
  if (map_source_ != "full" && map_source_ != "updates") {
    RCLCPP_ERROR(get_logger(), "map_source must be \"full\" or \"updates\"");
    return CallbackReturn::FAILURE;
  }
  tracker_ = std::make_unique<ObstacleTracker>(o);
  camera_tracker_.reset();
  if (get_parameter("camera_tracking.enabled").as_bool() && !extra_cloud_topics_.empty()) {
    TrackerOptions co = o;
    co.fov_down = get_parameter("camera_tracking.fov_down").as_double();
    camera_tracker_ = std::make_unique<ObstacleTracker>(co);
    camera_stride_ = static_cast<int>(std::max<int64_t>(1, get_parameter("camera_tracking.stride").as_int()));
    camera_duplicate_margin_ = get_parameter("camera_tracking.duplicate_margin").as_double();
  }

  static_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(static_topic_, rclcpp::SensorDataQoS());
  obstacles_pub_ = create_publisher<uav_nav_msgs::msg::DynamicObstacleArray>(obstacles_topic_, rclcpp::QoS(5));
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", rclcpp::QoS(1));
  // Its waitForTransform (the message filters') cannot throw when the buffer is cleared
  // by a jump back in sim time.
  tf_buffer_ = std::make_shared<uav_nav_core::TfBuffer>(
    get_clock(), std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("none");
  diagnostics_->add("perception", this, &PerceptionNode::diagnose);
  std::string extra;
  for (const auto & topic : extra_cloud_topics_) {extra += ", " + topic;}
  RCLCPP_INFO(
    get_logger(), "Configured: %s -> %s (static) + %s (moving objects), map from %s%s%s",
    cloud_topic_.c_str(), static_topic_.c_str(), obstacles_topic_.c_str(), map_source_.c_str(),
    extra.empty() ? "" : camera_tracker_ ? "; moving objects also tracked in" : "; moving objects removed from",
    extra.empty() ? "" : extra.substr(1).c_str());
  return CallbackReturn::SUCCESS;
}

PerceptionNode::CallbackReturn PerceptionNode::on_activate(const rclcpp_lifecycle::State &)
{
  static_pub_->on_activate();
  obstacles_pub_->on_activate();
  marker_pub_->on_activate();
  map_sub_ = std::make_unique<uav_nav_core::MapSubscription>(
    *this, map_source_, map_topic_, map_updates_topic_,
    [this](std::shared_ptr<const uav_nav_core::VoxelMap> m) {
      if (!m) {return;}
      std::lock_guard<std::mutex> lock(scan_mutex_);
      map_ = m->snapshot;
    });
  active_ = true;
  cloud_sub_ = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>();
  cloud_sub_->subscribe(this, cloud_topic_, rclcpp::SensorDataQoS());
  cloud_filter_ = std::make_shared<CloudFilter>(
    *cloud_sub_, *tf_buffer_, map_frame_, 5, get_node_logging_interface(),
    get_node_clock_interface(), 1s);
  cloud_filter_->registerCallback(&PerceptionNode::cloudCallback, this);
  extra_clouds_.clear();
  for (const auto & topic : extra_cloud_topics_) {
    CloudInput in;
    in.sub = std::make_unique<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>();
    in.sub->subscribe(this, topic, rclcpp::SensorDataQoS());
    in.filter = std::make_shared<CloudFilter>(
      *in.sub, *tf_buffer_, map_frame_, 5, get_node_logging_interface(),
      get_node_clock_interface(), 1s);
    in.filter->registerCallback(&PerceptionNode::extraCloudCallback, this);
    extra_clouds_.push_back(std::move(in));
  }
  return CallbackReturn::SUCCESS;
}

PerceptionNode::CallbackReturn PerceptionNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  for (auto & in : extra_clouds_) {in.filter.reset();}
  extra_clouds_.clear();
  cloud_filter_.reset();
  cloud_sub_.reset();
  map_sub_.reset();
  static_pub_->on_deactivate();
  obstacles_pub_->on_deactivate();
  marker_pub_->on_deactivate();
  std::lock_guard<std::mutex> lock(scan_mutex_);
  if (tracker_) {tracker_->reset();}
  if (camera_tracker_) {camera_tracker_->reset();}
  lidar_pose_ = camera_pose_ = SensorPose();
  return CallbackReturn::SUCCESS;
}

PerceptionNode::CallbackReturn PerceptionNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  diagnostics_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  static_pub_.reset();
  obstacles_pub_.reset();
  marker_pub_.reset();
  std::lock_guard<std::mutex> lock(scan_mutex_);
  tracker_.reset();
  camera_tracker_.reset();
  map_.reset();
  return CallbackReturn::SUCCESS;
}

PerceptionNode::CallbackReturn PerceptionNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (active_) {on_deactivate(state);}
  return on_cleanup(state);
}

bool PerceptionNode::loadScan(
  const sensor_msgs::msg::PointCloud2 & msg, Eigen::Matrix3d & rot, Eigen::Vector3d & origin)
{
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(map_frame_, msg.header.frame_id, msg.header.stamp);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropping scan: %s", e.what());
    return false;
  }
  const auto & tr = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
  origin = Eigen::Vector3d(tr.x, tr.y, tr.z);

  // The points that can be objects: finite, within range, between min_z and max_z.
  const size_t n = static_cast<size_t>(msg.width) * msg.height;
  points_.clear();
  index_.clear();
  points_.reserve(n);
  index_.reserve(n);
  sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  const double max_r2 = max_range_ * max_range_;
  for (size_t i = 0; x != x.end(); ++x, ++y, ++z, ++i) {
    if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {continue;}
    const Eigen::Vector3d local(*x, *y, *z);
    if (local.squaredNorm() > max_r2) {continue;}
    const Eigen::Vector3d p = rot * local + origin;
    if (p.z() < min_z_ || p.z() > max_z_) {continue;}
    points_.push_back(p);
    index_.push_back(i);
  }
  return true;
}

void PerceptionNode::extraCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  if (!active_ || !tracker_) {return;}
  const auto t0 = std::chrono::steady_clock::now();
  Eigen::Matrix3d rot;
  Eigen::Vector3d origin;
  if (!loadScan(*msg, rot, origin)) {return;}
  const double t = rclcpp::Time(msg->header.stamp).seconds();
  auto dynamic = tracker_->inMovingObjects(points_, t, extra_margin_, coast_growth_);
  if (camera_tracker_) {
    // Every stride-th pixel of every stride-th row (an organised cloud), or every stride^2-th
    // point: about the lidar's point count, enough for objects close in front.
    const size_t stride = static_cast<size_t>(camera_stride_);
    const size_t width = msg->height > 1 ? msg->width : 0;
    std::vector<Eigen::Vector3d> sparse;
    sparse.reserve(points_.size() / (stride * stride) + 1);
    for (size_t k = 0; k < points_.size(); ++k) {
      const size_t i = index_[k];
      const bool keep = width ? ((i / width) % stride == 0 && (i % width) % stride == 0) :
        i % (stride * stride) == 0;
      if (keep) {sparse.push_back(points_[k]);}
    }
    const bool steady = steadySince(camera_pose_, t, rot, origin);
    camera_tracker_->update(t, sparse, origin, map_, steady);
    const auto in_camera = camera_tracker_->inMovingObjects(points_, t, extra_margin_, coast_growth_);
    for (size_t k = 0; k < dynamic.size(); ++k) {dynamic[k] |= in_camera[k];}
  }
  extra_removed_ += publishStatic(*msg, dynamic);
  ++extra_scans_;
  ++diag_extra_scans_;
  diag_extra_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void PerceptionNode::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  if (!active_ || !tracker_) {return;}
  const auto t0 = std::chrono::steady_clock::now();
  Eigen::Matrix3d rot;
  Eigen::Vector3d origin;
  if (!loadScan(*msg, rot, origin)) {return;}
  const double t = rclcpp::Time(msg->header.stamp).seconds();
  // Is the sensor pose steady? Fast turns and climbs are when it is least certain.
  const bool steady = steadySince(lidar_pose_, t, rot, origin);
  unsteady_scans_ += !steady;
  auto dynamic = tracker_->update(t, points_, origin, map_, steady);
  if (camera_tracker_) {
    // What the camera tracks is not mapped from the lidar either.
    const auto in_camera = camera_tracker_->inMovingObjects(points_, t, extra_margin_, coast_growth_);
    for (size_t k = 0; k < dynamic.size(); ++k) {dynamic[k] |= in_camera[k];}
  }

  // Moving objects first: the map server clears their trail before it maps the static scan.
  auto out = std::make_unique<uav_nav_msgs::msg::DynamicObstacleArray>();
  out->header.stamp = msg->header.stamp;
  out->header.frame_id = map_frame_;
  // The lidar's moving objects, then the camera's that no lidar track covers.
  auto moving = tracker_->moving();
  const size_t from_lidar = moving.size();
  if (camera_tracker_) {
    for (auto track : camera_tracker_->moving()) {
      Eigen::AlignedBox3d box(track.predicted(t) - 0.5 * track.size, track.predicted(t) + 0.5 * track.size);
      box.min().array() -= camera_duplicate_margin_;
      box.max().array() += camera_duplicate_margin_;
      bool duplicate = false;
      for (size_t i = 0; i < from_lidar && !duplicate; ++i) {
        const Eigen::Vector3d c = moving[i].predicted(t);
        duplicate = box.intersects(Eigen::AlignedBox3d(c - 0.5 * moving[i].size, c + 0.5 * moving[i].size));
      }
      if (duplicate) {continue;}
      track.id += kCameraIdOffset;
      moving.push_back(std::move(track));
      ++camera_published_;
    }
  }
  for (const auto & track : moving) {
    uav_nav_msgs::msg::DynamicObstacle o;
    o.id = track.id;
    const Eigen::Vector3d c = track.predicted(t);  // out of view: where it should be now
    // The longer it is predicted rather than seen, the less sure where it is (it may turn):
    // the box grows by coast_growth * speed * time since it was last fully seen, per side.
    const double unsure = coast_growth_ * track.velocity.head<2>().norm() * std::max(0.0, t - track.last_time);
    const Eigen::Vector3d size = track.size + Eigen::Vector3d(2.0 * unsure, 2.0 * unsure, 0.0);
    o.position.x = c.x();
    o.position.y = c.y();
    o.position.z = c.z();
    o.velocity.x = track.velocity.x();
    o.velocity.y = track.velocity.y();
    o.velocity.z = track.velocity.z();
    o.size.x = size.x();
    o.size.y = size.y();
    o.size.z = size.z();
    o.floating = track.floating;
    auto trail = track.trailBox();
    trail.extend(Eigen::AlignedBox3d(c - 0.5 * track.size, c + 0.5 * track.size));
    o.trail_min.x = trail.min().x();
    o.trail_min.y = trail.min().y();
    o.trail_min.z = trail.min().z();
    o.trail_max.x = trail.max().x();
    o.trail_max.y = trail.max().y();
    o.trail_max.z = trail.max().z();
    out->obstacles.push_back(o);
  }
  obstacles_pub_->publish(std::move(out));

  const size_t removed = publishStatic(*msg, dynamic);
  if (markers_) {publishMarkers(msg->header);}

  ++scans_;
  ++diag_scans_;
  removed_points_ += removed;
  diag_points_ += removed;
  diag_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  last_scan_time_ = now();
}

bool PerceptionNode::steadySince(
  SensorPose & pose, double t, const Eigen::Matrix3d & rot, const Eigen::Vector3d & origin) const
{
  bool steady = true;
  if (pose.time && t > *pose.time + 1e-3) {
    const double dt = t - *pose.time;
    const double turn = Eigen::AngleAxisd(pose.rotation.transpose() * rot).angle() / dt;
    const double climb = std::abs(origin.z() - pose.origin.z()) / dt;
    steady = turn <= max_turn_rate_ && climb <= max_vertical_speed_;
  }
  pose.time = t;
  pose.rotation = rot;
  pose.origin = origin;
  return steady;
}

size_t PerceptionNode::publishStatic(
  const sensor_msgs::msg::PointCloud2 & msg, const std::vector<uint8_t> & dynamic)
{
  // The scan without the points of moving objects, bytes as they came.
  const size_t n = static_cast<size_t>(msg.width) * msg.height;
  std::vector<uint8_t> drop(n, 0);
  size_t removed = 0;
  for (size_t k = 0; k < dynamic.size(); ++k) {
    if (dynamic[k]) {
      drop[index_[k]] = 1;
      ++removed;
    }
  }
  auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
  cloud->header = msg.header;
  cloud->fields = msg.fields;
  cloud->is_bigendian = msg.is_bigendian;
  cloud->point_step = msg.point_step;
  cloud->is_dense = msg.is_dense;
  if (removed == 0) {
    cloud->height = msg.height;
    cloud->width = msg.width;
    cloud->row_step = msg.row_step;
    cloud->data = msg.data;
  } else {
    cloud->height = 1;
    cloud->width = static_cast<uint32_t>(n - removed);
    cloud->row_step = cloud->width * cloud->point_step;
    cloud->data.resize(static_cast<size_t>(cloud->row_step));
    // Organised clouds are read row by row; unorganised ones are one row.
    const size_t step = msg.point_step;
    uint8_t * dst = cloud->data.data();
    for (size_t i = 0; i < n; ++i) {
      if (drop[i]) {continue;}
      const size_t row = msg.width ? i / msg.width : 0, col = msg.width ? i % msg.width : 0;
      std::memcpy(dst, msg.data.data() + row * msg.row_step + col * step, step);
      dst += step;
    }
  }
  static_pub_->publish(std::move(cloud));
  return removed;
}

void PerceptionNode::publishMarkers(const std_msgs::msg::Header & header)
{
  if (marker_pub_->get_subscription_count() == 0) {return;}
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  int id = 0;
  std::vector<Track> all = tracker_->tracks();
  if (camera_tracker_) {
    for (auto tr : camera_tracker_->tracks()) {
      tr.id += kCameraIdOffset;
      all.push_back(std::move(tr));
    }
  }
  for (const auto & tr : all) {
    visualization_msgs::msg::Marker box;
    box.header.frame_id = map_frame_;
    box.header.stamp = header.stamp;
    const std::string sensor = tr.id >= kCameraIdOffset ? "camera_" : "";
    box.ns = sensor + (tr.moving ? "moving" : "tracked");
    box.id = id++;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.pose.position.x = tr.centre.x();
    box.pose.position.y = tr.centre.y();
    box.pose.position.z = tr.centre.z();
    box.pose.orientation.w = 1.0;
    box.scale.x = std::max(tr.size.x(), 0.05);
    box.scale.y = std::max(tr.size.y(), 0.05);
    box.scale.z = std::max(tr.size.z(), 0.05);
    box.color.r = tr.moving ? 1.0f : 0.6f;
    box.color.g = tr.moving ? 0.3f : 0.6f;
    box.color.b = tr.moving ? 0.0f : 0.6f;
    box.color.a = tr.moving ? 0.6f : 0.15f;
    arr.markers.push_back(box);
    if (!tr.moving) {continue;}
    visualization_msgs::msg::Marker arrow = box;
    arrow.ns = "velocity";
    arrow.id = id++;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.pose = geometry_msgs::msg::Pose();
    arrow.pose.orientation.w = 1.0;
    geometry_msgs::msg::Point a, b;
    a.x = tr.centre.x();
    a.y = tr.centre.y();
    a.z = tr.centre.z();
    b.x = a.x + tr.velocity.x();
    b.y = a.y + tr.velocity.y();
    b.z = a.z + tr.velocity.z();
    arrow.points = {a, b};
    arrow.scale.x = 0.08;
    arrow.scale.y = 0.16;
    arrow.scale.z = 0.16;
    arrow.color.a = 1.0f;
    arr.markers.push_back(arrow);
  }
  marker_pub_->publish(arr);
}

void PerceptionNode::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  std::lock_guard<std::mutex> lock(scan_mutex_);
  const double age = last_scan_time_ ? (now() - *last_scan_time_).seconds() : -1.0;
  size_t moving = 0, tracked = 0;
  if (tracker_) {
    for (const auto & tr : tracker_->tracks()) {
      ++tracked;
      moving += tr.moving;
    }
  }
  if (!active_) {
    stat.summary(DiagnosticStatus::WARN, "inactive");
  } else if (!last_scan_time_) {
    stat.summary(DiagnosticStatus::WARN, "no scan on " + cloud_topic_ + " (or no transform to " + map_frame_ + ")");
  } else if (age > 1.0) {
    stat.summaryf(DiagnosticStatus::WARN, "no scan for %.1f s: the map gets no static scans", age);
  } else if (!map_) {
    stat.summary(DiagnosticStatus::WARN, "no map yet: nothing can be confirmed as moving");
  } else {
    stat.summaryf(DiagnosticStatus::OK, "%zu moving object%s", moving, moving == 1 ? "" : "s");
  }
  stat.addf("moving objects", "%zu", moving);
  stat.addf("tracked clusters", "%zu", tracked);
  stat.addf("scans (total)", "%zu", scans_);
  stat.addf("points removed (total)", "%zu", removed_points_);
  stat.addf("points removed [per scan]", "%.1f", diag_scans_ ? static_cast<double>(diag_points_) / diag_scans_ : 0.0);
  stat.addf("processing [ms/scan]", "%.2f", diag_scans_ ? diag_ms_ / diag_scans_ : 0.0);
  stat.addf("unsteady scans (total, not voting)", "%zu", unsteady_scans_);
  stat.addf("last scan age [s]", "%.2f", age);
  if (!extra_cloud_topics_.empty()) {
    stat.addf("extra cloud scans (total)", "%zu", extra_scans_);
    stat.addf("extra cloud points removed (total)", "%zu", extra_removed_);
    stat.addf("extra cloud processing [ms/scan]", "%.2f",
      diag_extra_scans_ ? diag_extra_ms_ / diag_extra_scans_ : 0.0);
  }
  if (camera_tracker_) {
    size_t camera_moving = 0;
    for (const auto & tr : camera_tracker_->tracks()) {camera_moving += tr.moving;}
    stat.addf("camera: moving objects", "%zu", camera_moving);
    stat.addf("camera: tracked clusters", "%zu", camera_tracker_->tracks().size());
    stat.addf("camera-only moving-object messages (total)", "%zu", camera_published_);
  }
  diag_scans_ = diag_points_ = diag_extra_scans_ = 0;
  diag_ms_ = diag_extra_ms_ = 0.0;
}

}  // namespace uav_perception

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_perception::PerceptionNode)
