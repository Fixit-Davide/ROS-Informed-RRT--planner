#include "uav_controller_server/controller_server.hpp"
#include "uav_controller_server/dodge.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

#include <px4_ros2/utils/message_version.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::BatteryStatus;
using px4_msgs::msg::FailsafeFlags;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleCommandAck;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

namespace uav_controller_server
{

namespace
{

Eigen::Vector3d toVec(const std::vector<double> & v, const std::string & name)
{
  if (v.size() != 3) {throw std::invalid_argument(name + " must have 3 elements");}
  return {v[0], v[1], v[2]};
}

// PX4 topic name for message T: uXRCE-DDS appends the message version (_v1, ...), PX4's
// native Zenoh bridge does not (px4_ros2 knows which RMW is in use).
template<typename T>
std::string px4Topic(const std::string & base)
{
  return base + px4_ros2::getMessageNameVersion<T>();
}

// The failsafe flags that are set, by name.
std::vector<std::string> failsafeReasons(const FailsafeFlags & f)
{
  std::vector<std::string> out;
  const auto add = [&out](bool set, const char * name) {if (set) {out.emplace_back(name);}};
  add(f.local_position_invalid, "local position invalid");
  add(f.local_altitude_invalid, "local altitude invalid");
  add(f.local_velocity_invalid, "local velocity invalid");
  add(f.attitude_invalid, "attitude invalid");
  add(f.offboard_control_signal_lost, "offboard signal lost");
  add(f.manual_control_signal_lost, "RC lost");
  add(f.gcs_connection_lost, "GCS connection lost");
  add(f.battery_warning >= BatteryStatus::WARNING_LOW &&
    f.battery_warning != BatteryStatus::WARNING_CHARGING, "battery low");
  add(f.battery_low_remaining_time, "battery: low remaining flight time");
  add(f.battery_unhealthy, "battery unhealthy");
  add(f.gf_emer_breach || f.gf_cont_breach, "geofence breached");
  add(f.fd_critical_failure, "critical failure");
  add(f.fd_motor_failure, "motor failure");
  add(f.wind_limit_exceeded, "wind limit exceeded");
  add(f.flight_time_limit_exceeded, "flight time limit exceeded");
  add(f.position_accuracy_low, "position accuracy low");
  return out;
}

std::string join(const std::vector<std::string> & v)
{
  std::string out;
  for (const auto & x : v) {out += (out.empty() ? "" : ", ") + x;}
  return out;
}

}  // namespace

ControllerServer::ControllerServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("controller_server", options)
{
  declare_parameter<std::string>("map_frame", "map");
  declare_parameter<std::string>("frame_convention", "nwu");
  declare_parameter<std::vector<double>>("robot.size", {0.90, 0.90, 0.60});
  declare_parameter<std::vector<double>>("bounds.min", {-20.0, -20.0, 0.5});
  declare_parameter<double>("rate_hz", 20.0);
  declare_parameter<double>("block_check_rate_hz", 5.0);
  declare_parameter<double>("collision_check_resolution", 0.1);
  declare_parameter<double>("acceptance_radius", 0.3);
  declare_parameter<double>("takeoff_altitude", 2.0);
  declare_parameter<std::string>("path_follower.plugin", "uav_controllers::MpcFollower");
  declare_parameter<double>("stop_margin", 0.5);
  declare_parameter<double>("clearance_speed.min_speed", 0.6);
  declare_parameter<double>("clearance_speed.per_metre", 0.0);  // 0: off
  declare_parameter<bool>("auto_arm", false);
  declare_parameter<bool>("reset_map_on_takeoff", true);
  declare_parameter<std::string>("map_reset_service", "/map_server/reset_map");
  declare_parameter<int>("px4.target_system", 1);
  declare_parameter<int>("px4.target_component", 1);
  // offboard: PX4 OFFBOARD mode. external_mode: a PX4 flight mode of its own (mode_name),
  // registered with the PX4 ROS 2 Interface Library.
  declare_parameter<std::string>("px4.interface", "external_mode");
  declare_parameter<std::string>("px4.mode_name", "UAV Nav");
  // Not arming (auto_arm, or in the external mode at all) with less battery than this, or
  // at this BatteryStatus warning or worse (1 low, 2 critical, 3 emergency).
  declare_parameter<double>("safety.min_battery_to_fly", 0.3);
  declare_parameter<int>("safety.refuse_battery_warning", BatteryStatus::WARNING_LOW);
  declare_parameter<std::string>(
    "topics.vehicle_odometry", px4Topic<VehicleOdometry>("/fmu/out/vehicle_odometry"));
  declare_parameter<std::string>(
    "topics.vehicle_status", px4Topic<VehicleStatus>("/fmu/out/vehicle_status"));
  declare_parameter<std::string>(
    "topics.vehicle_command_ack", px4Topic<VehicleCommandAck>("/fmu/out/vehicle_command_ack"));
  declare_parameter<std::string>(
    "topics.battery_status", px4Topic<BatteryStatus>("/fmu/out/battery_status"));
  declare_parameter<std::string>(
    "topics.vehicle_land_detected", px4Topic<VehicleLandDetected>("/fmu/out/vehicle_land_detected"));
  declare_parameter<std::string>(
    "topics.vehicle_local_position", px4Topic<VehicleLocalPosition>("/fmu/out/vehicle_local_position"));
  declare_parameter<std::string>(
    "topics.failsafe_flags", px4Topic<FailsafeFlags>("/fmu/out/failsafe_flags"));
  declare_parameter<std::string>(
    "topics.offboard_control_mode", px4Topic<OffboardControlMode>("/fmu/in/offboard_control_mode"));
  declare_parameter<std::string>(
    "topics.trajectory_setpoint", px4Topic<TrajectorySetpoint>("/fmu/in/trajectory_setpoint"));
  declare_parameter<std::string>(
    "topics.vehicle_command", px4Topic<VehicleCommand>("/fmu/in/vehicle_command"));
  declare_parameter<std::string>("topics.map", "voxel_map");
  declare_parameter<std::string>("topics.map_updates", "voxel_map_updates");
  declare_parameter<std::string>("map_source", "full");  // or "updates" (separate processes)
  declare_parameter<double>("diagnostics.odometry_timeout", 0.5);
  declare_parameter<double>("diagnostics.status_timeout", 3.0);
  declare_parameter<double>("diagnostics.map_timeout", 3.0);
  declare_parameter<std::string>("dynamic_obstacles.topic", "");  // e.g. dynamic_obstacles
  declare_parameter<double>("dynamic_obstacles.timeout", 0.5);
  declare_parameter<double>("dynamic_obstacles.prediction_time", 2.0);
  declare_parameter<double>("dynamic_obstacles.margin", 0.1);
  declare_parameter<bool>("dynamic_obstacles.timed", true);
  declare_parameter<double>("dynamic_obstacles.arrival.fast_speed", 1.5);
  declare_parameter<double>("dynamic_obstacles.arrival.slow_speed", 0.75);
  declare_parameter<double>("dynamic_obstacles.arrival.slack", 0.5);
  declare_parameter<double>("bounds.ceiling", 0.0);  // highest a dodge may go (0: no dodge)
  declare_parameter<bool>("dodge.enabled", true);
  declare_parameter<double>("dodge.horizon", 1.5);
  declare_parameter<double>("dodge.margin", 0.3);
  declare_parameter<double>("dodge.climb_rate", 1.0);
  declare_parameter<bool>("safety_filter.enabled", false);
  declare_parameter<double>("safety_filter.alpha", 1.0);
  declare_parameter<double>("safety_filter.range", 3.0);
  declare_parameter<double>("safety_filter.margin", 0.2);
  declare_parameter<double>("safety_filter.max_speed", 2.0);
  declare_parameter<double>("safety_filter.return_rate", 0.5);
  declare_parameter<double>("safety_filter.max_offset", 3.0);
  declare_parameter<bool>("safety_filter.static_obstacles", true);
  declare_parameter<double>("dodge.descent_rate", 0.4);
  declare_parameter<double>("dodge.hold_time", 1.0);
  declare_parameter<double>("dodge.reaction_delay", 0.3);  // [s] PX4 starting to move
  declare_parameter<bool>("escape.enabled", true);
  declare_parameter<double>("escape.max_distance", 2.0);  // [m] farthest way out tried
  declare_parameter<double>("escape.margin", 0.3);        // [m] beyond the first free point
  declare_parameter<bool>("seen_space.enabled", true);
  declare_parameter<double>("seen_space.min_fraction", 0.6);
  declare_parameter<double>("seen_space.lead", 0.5);
  // The same on a steep climb (path more than 45 deg up). The lidar cannot see straight up,
  // so every climb is into unseen space; a climb brakes by cutting thrust, without the tilt
  // a horizontal stop needs, and an overhead obstacle wider than the lidar's blind cone has
  // been seen at an angle on the way. 1 m: about 1 m/s instead of 0.6 m/s.
  declare_parameter<double>("seen_space.climb_lead", 1.0);
  declare_parameter<double>("seen_space.check_distance", 6.0);
  // [m] per side around the robot box: the escape starts when something comes this close
  declare_parameter<double>("escape.trigger_margin", 0.15);
}

// ============================================================================
// Lifecycle
// ============================================================================

ControllerServer::CallbackReturn ControllerServer::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    map_frame_ = get_parameter("map_frame").as_string();
    world_frame_ = worldFrameFromString(get_parameter("frame_convention").as_string());
    robot_size_ = toVec(get_parameter("robot.size").as_double_array(), "robot.size");
    min_altitude_ = toVec(get_parameter("bounds.min").as_double_array(), "bounds.min").z();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  control_rate_ = get_parameter("rate_hz").as_double();
  block_check_rate_ = get_parameter("block_check_rate_hz").as_double();
  check_resolution_ = get_parameter("collision_check_resolution").as_double();
  acceptance_radius_ = get_parameter("acceptance_radius").as_double();
  takeoff_altitude_ = get_parameter("takeoff_altitude").as_double();
  stop_margin_ = get_parameter("stop_margin").as_double();
  clearance_min_speed_ = get_parameter("clearance_speed.min_speed").as_double();
  clearance_per_metre_ = get_parameter("clearance_speed.per_metre").as_double();
  if (!(clearance_min_speed_ > 0.0) || !(clearance_per_metre_ >= 0.0)) {
    throw std::invalid_argument(
      "clearance_speed.min_speed must be > 0 and clearance_speed.per_metre >= 0");
  }
  seen_enabled_ = get_parameter("seen_space.enabled").as_bool();
  seen_min_fraction_ = std::clamp(get_parameter("seen_space.min_fraction").as_double(), 0.0, 1.0);
  seen_lead_ = std::max(0.05, get_parameter("seen_space.lead").as_double());
  seen_climb_lead_ = std::max(seen_lead_, get_parameter("seen_space.climb_lead").as_double());
  seen_check_distance_ = std::max(seen_lead_, get_parameter("seen_space.check_distance").as_double());
  auto_arm_ = get_parameter("auto_arm").as_bool();
  reset_map_on_takeoff_ = get_parameter("reset_map_on_takeoff").as_bool();
  reset_service_ = get_parameter("map_reset_service").as_string();
  follower_type_ = get_parameter("path_follower.plugin").as_string();
  target_system_ = static_cast<int>(get_parameter("px4.target_system").as_int());
  target_component_ = static_cast<int>(get_parameter("px4.target_component").as_int());
  t_odom_ = get_parameter("topics.vehicle_odometry").as_string();
  t_status_ = get_parameter("topics.vehicle_status").as_string();
  t_offboard_ = get_parameter("topics.offboard_control_mode").as_string();
  t_setpoint_ = get_parameter("topics.trajectory_setpoint").as_string();
  t_command_ = get_parameter("topics.vehicle_command").as_string();
  t_ack_ = get_parameter("topics.vehicle_command_ack").as_string();
  t_battery_ = get_parameter("topics.battery_status").as_string();
  t_land_ = get_parameter("topics.vehicle_land_detected").as_string();
  t_local_position_ = get_parameter("topics.vehicle_local_position").as_string();
  t_failsafe_flags_ = get_parameter("topics.failsafe_flags").as_string();
  px4_interface_ = get_parameter("px4.interface").as_string();
  mode_name_ = get_parameter("px4.mode_name").as_string();
  min_battery_to_fly_ = static_cast<float>(get_parameter("safety.min_battery_to_fly").as_double());
  refuse_battery_warning_ = static_cast<uint8_t>(
    std::clamp<int64_t>(get_parameter("safety.refuse_battery_warning").as_int(), 0, 255));
  if (px4_interface_ != "offboard" && px4_interface_ != "external_mode") {
    RCLCPP_ERROR(get_logger(), "px4.interface must be \"offboard\" or \"external_mode\"");
    return CallbackReturn::FAILURE;
  }
  if (px4_interface_ == "external_mode" && (mode_name_.empty() || mode_name_.size() >= 25)) {
    RCLCPP_ERROR(get_logger(), "px4.mode_name must have 1 to 24 characters");
    return CallbackReturn::FAILURE;
  }
  t_map_ = get_parameter("topics.map").as_string();
  t_map_updates_ = get_parameter("topics.map_updates").as_string();
  map_source_ = get_parameter("map_source").as_string();
  if (map_source_ != "full" && map_source_ != "updates") {
    RCLCPP_ERROR(get_logger(), "map_source must be \"full\" or \"updates\"");
    return CallbackReturn::FAILURE;
  }
  odom_timeout_ = get_parameter("diagnostics.odometry_timeout").as_double();
  status_timeout_ = get_parameter("diagnostics.status_timeout").as_double();
  map_timeout_ = get_parameter("diagnostics.map_timeout").as_double();
  obstacles_topic_ = get_parameter("dynamic_obstacles.topic").as_string();
  obstacles_timeout_ = get_parameter("dynamic_obstacles.timeout").as_double();
  prediction_time_ = get_parameter("dynamic_obstacles.prediction_time").as_double();
  obstacle_margin_ = get_parameter("dynamic_obstacles.margin").as_double();
  timed_obstacles_ = get_parameter("dynamic_obstacles.timed").as_bool();
  arrival_.fast_speed = get_parameter("dynamic_obstacles.arrival.fast_speed").as_double();
  arrival_.slow_speed = get_parameter("dynamic_obstacles.arrival.slow_speed").as_double();
  arrival_.slack = get_parameter("dynamic_obstacles.arrival.slack").as_double();
  dodge_ceiling_ = get_parameter("bounds.ceiling").as_double();
  dodge_enabled_ = get_parameter("dodge.enabled").as_bool() && dodge_ceiling_ > 0.0;
  dodge_horizon_ = get_parameter("dodge.horizon").as_double();
  dodge_margin_ = get_parameter("dodge.margin").as_double();
  dodge_climb_rate_ = get_parameter("dodge.climb_rate").as_double();
  dodge_descent_rate_ = get_parameter("dodge.descent_rate").as_double();
  dodge_hold_time_ = get_parameter("dodge.hold_time").as_double();
  dodge_delay_ = std::max(0.0, get_parameter("dodge.reaction_delay").as_double());
  safety_enabled_ = get_parameter("safety_filter.enabled").as_bool();
  safety_.alpha = get_parameter("safety_filter.alpha").as_double();
  safety_.range = get_parameter("safety_filter.range").as_double();
  safety_margin_ = std::max(0.0, get_parameter("safety_filter.margin").as_double());
  safety_.max_speed = get_parameter("safety_filter.max_speed").as_double();
  safety_return_rate_ = std::max(0.0, get_parameter("safety_filter.return_rate").as_double());
  safety_max_offset_ = std::max(0.0, get_parameter("safety_filter.max_offset").as_double());
  safety_static_ = get_parameter("safety_filter.static_obstacles").as_bool();
  if (safety_enabled_ && (!(safety_.alpha > 0.0) || !(safety_.range > 0.0) ||
    !(safety_.max_speed > 0.0)))
  {
    throw std::invalid_argument("safety_filter.alpha, .range and .max_speed must be > 0");
  }
  escape_enabled_ = get_parameter("escape.enabled").as_bool();
  escape_max_distance_ = get_parameter("escape.max_distance").as_double();
  escape_margin_ = get_parameter("escape.margin").as_double();
  escape_trigger_margin_ = std::max(0.0, get_parameter("escape.trigger_margin").as_double());
  if (!(control_rate_ > 2.0) || !(block_check_rate_ > 0.0)) {
    RCLCPP_ERROR(get_logger(), "rate_hz must be > 2 (PX4 offboard) and block_check_rate_hz > 0");
    return CallbackReturn::FAILURE;
  }

  offboard_pub_ = create_publisher<OffboardControlMode>(t_offboard_, 10);
  setpoint_pub_ = create_publisher<TrajectorySetpoint>(t_setpoint_, 10);
  command_pub_ = create_publisher<VehicleCommand>(t_command_, 10);
  state_pub_ = create_publisher<State>("~/state", rclcpp::QoS(1).transient_local());
  traj_pub_ = create_publisher<nav_msgs::msg::Path>("~/trajectory", rclcpp::QoS(1).transient_local());
  reset_client_ = create_client<std_srvs::srv::Empty>(reset_service_);
  try {
    try {
      follower_ = follower_loader_.createSharedInstance(follower_type_);
    } catch (const pluginlib::LibraryLoadException & e) {
      // MpcFollower (the default) is only built where CasADi is installed: without it, the
      // jerk-limited follower it smooths flies alone.
      const std::string plain = "uav_controllers::JerkLimitedFollower";
      if (follower_type_ == plain) {throw;}
      RCLCPP_WARN(
        get_logger(), "Path follower '%s' is not built here (%s): using %s", follower_type_.c_str(),
        e.what(), plain.c_str());
      follower_type_ = plain;
      follower_ = follower_loader_.createSharedInstance(follower_type_);
    }
    follower_->configure(shared_from_this(), "path_follower");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Cannot load path follower '%s': %s", follower_type_.c_str(), e.what());
    follower_.reset();
    return CallbackReturn::FAILURE;
  }

  RCLCPP_INFO(
    get_logger(), "Configured: %.0f Hz, frame %s, auto_arm %s, follower %s, PX4 %s, %s", control_rate_,
    world_frame_ == WorldFrame::ENU ? "ENU" : "NWU", auto_arm_ ? "true" : "false",
    follower_type_.c_str(),
    px4_interface_ == "offboard" ? "OFFBOARD mode" : ("mode '" + mode_name_ + "'").c_str(),
    seen_enabled_ ? "stops within seen space" : "unseen space flown at speed");
  diagnostics_ = std::make_unique<diagnostic_updater::Updater>(this);
  diagnostics_->setHardwareID("px4 system " + std::to_string(target_system_));
  diagnostics_->add("controller", this, &ControllerServer::diagnose);
  return CallbackReturn::SUCCESS;
}

ControllerServer::CallbackReturn ControllerServer::on_activate(const rclcpp_lifecycle::State &)
{
  offboard_pub_->on_activate();
  setpoint_pub_->on_activate();
  command_pub_->on_activate();
  state_pub_->on_activate();
  traj_pub_->on_activate();
  follower_->activate();

  const auto px4_qos = rclcpp::SensorDataQoS().keep_last(5);
  odom_sub_ = create_subscription<VehicleOdometry>(
    t_odom_, px4_qos, [this](VehicleOdometry::SharedPtr m) {odometryCallback(m);});
  status_sub_ = create_subscription<VehicleStatus>(
    t_status_, px4_qos, [this](VehicleStatus::SharedPtr m) {statusCallback(m);});
  // Acks come once per command: keep a few.
  ack_sub_ = create_subscription<VehicleCommandAck>(
    t_ack_, rclcpp::QoS(10).best_effort(), [this](VehicleCommandAck::SharedPtr m) {ackCallback(m);});
  subscribeHealth(px4_qos);
  commands_.reset();
  if (px4_interface_ == "external_mode") {
    rclcpp::NodeOptions mode_options;
    mode_options.use_global_arguments(false);
    mode_options.parameter_overrides({rclcpp::Parameter("use_sim_time", get_parameter("use_sim_time").as_bool())});
    px4_mode_ = std::make_unique<Px4ExternalMode>(
      std::string(get_name()) + "_px4_mode", mode_name_, control_rate_, takeoff_altitude_,
      mode_options);
    px4_mode_->start();
  }
  map_sub_ = std::make_unique<uav_nav_core::MapSubscription>(
    *this, map_source_, t_map_, t_map_updates_,
    [this](std::shared_ptr<const uav_nav_core::VoxelMap> m) {mapCallback(std::move(m));});
  obstacles_sub_ = std::make_unique<uav_nav_core::DynamicObstacleSubscription>(*this, obstacles_topic_);

  action_server_ = rclcpp_action::create_server<FollowPath>(
    this, "follow_path",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowPath::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<GoalHandle> gh) {acceptPath(gh);});
  replan_srv_ = create_service<uav_nav_msgs::srv::GetReplanStart>(
    "~/get_replan_start",
    [this](const std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Response> res) {replanStart(req, res);});
  land_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/land",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {land(res);});
  takeoff_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/takeoff",
    [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {takeoff(res);});

  control_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / control_rate_), [this]() {controlLoop();});
  block_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / block_check_rate_), [this]() {blockCheck();});
  return CallbackReturn::SUCCESS;
}

ControllerServer::CallbackReturn ControllerServer::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_WARN(get_logger(), "Deactivated: offboard setpoints stop, PX4 will fail over");
  finishGoal(false, FollowPath::Result::CANCELED, "controller server deactivated");
  control_timer_.reset();
  block_timer_.reset();
  replan_srv_.reset();
  land_srv_.reset();
  takeoff_srv_.reset();
  action_server_.reset();
  map_sub_.reset();
  obstacles_sub_.reset();
  status_sub_.reset();
  odom_sub_.reset();
  ack_sub_.reset();
  battery_sub_.reset();
  land_sub_.reset();
  local_position_sub_.reset();
  failsafe_sub_.reset();
  if (px4_mode_) {px4_mode_->stop(); px4_mode_.reset();}
  offboard_pub_->on_deactivate();
  setpoint_pub_->on_deactivate();
  command_pub_->on_deactivate();
  state_pub_->on_deactivate();
  traj_pub_->on_deactivate();
  follower_->deactivate();
  clearPath();
  state_ = State::WAIT_FOR_ODOM;
  odom_received_ = status_received_ = false;
  last_tick_.reset();
  return CallbackReturn::SUCCESS;
}

ControllerServer::CallbackReturn ControllerServer::on_cleanup(const rclcpp_lifecycle::State &)
{
  offboard_pub_.reset();
  setpoint_pub_.reset();
  command_pub_.reset();
  state_pub_.reset();
  traj_pub_.reset();
  diagnostics_.reset();
  reset_client_.reset();
  map_.reset();
  if (follower_) {follower_->cleanup();}
  follower_.reset();
  return CallbackReturn::SUCCESS;
}

ControllerServer::CallbackReturn ControllerServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  finishGoal(false, FollowPath::Result::CANCELED, "controller server shutting down");
  if (px4_mode_) {px4_mode_->stop(); px4_mode_.reset();}
  control_timer_.reset();
  block_timer_.reset();
  action_server_.reset();
  return CallbackReturn::SUCCESS;
}

// ============================================================================
// Callbacks
// ============================================================================

void ControllerServer::odometryCallback(const VehicleOdometry::SharedPtr msg)
{
  if (msg->pose_frame != VehicleOdometry::POSE_FRAME_NED) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "VehicleOdometry pose_frame is not NED, ignoring");
    return;
  }
  if (!std::isfinite(msg->position[0]) || !std::isfinite(msg->position[2])) {return;}
  position_ = nedToWorld({msg->position[0], msg->position[1], msg->position[2]}, world_frame_);
  yaw_ = nedYawToWorld(yawFromPx4Quaternion(msg->q.data()), world_frame_);
  odom_received_ = true;
  last_odom_time_ = now();
}

void ControllerServer::statusCallback(const VehicleStatus::SharedPtr msg)
{
  nav_state_ = msg->nav_state;
  arming_state_ = msg->arming_state;
  health_.failsafe = msg->failsafe;
  status_received_ = true;
  last_status_time_ = now();
}

void ControllerServer::ackCallback(const VehicleCommandAck::SharedPtr msg)
{
  // Only answers to this server's own commands (PX4 answers everyone on the same topic).
  if (msg->target_system != 1 || msg->target_component != 1) {return;}
  if (commands_.acked(msg->command, msg->result, now().seconds())) {
    const bool ok = msg->result == VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED ||
      msg->result == VehicleCommandAck::VEHICLE_CMD_RESULT_IN_PROGRESS;
    if (ok) {
      RCLCPP_INFO(get_logger(), "PX4 accepted %s", commandName(msg->command).c_str());
    } else {
      RCLCPP_WARN(
        get_logger(), "PX4 refused %s: %s%s", commandName(msg->command).c_str(),
        ackResultName(msg->result).c_str(),
        msg->command == VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM ?
        " (pre-arm checks: see the PX4 console or QGroundControl)" : "");
    }
  }
}

void ControllerServer::subscribeHealth(const rclcpp::QoS & qos)
{
  battery_sub_ = create_subscription<BatteryStatus>(
    t_battery_, qos, [this](BatteryStatus::SharedPtr m) {
      if (!m->connected) {return;}
      health_.battery_received = true;
      health_.battery_remaining = m->remaining;
      health_.battery_warning = m->warning;
    });
  land_sub_ = create_subscription<VehicleLandDetected>(
    t_land_, qos, [this](VehicleLandDetected::SharedPtr m) {
      health_.land_received = true;
      health_.landed = m->landed;
    });
  local_position_sub_ = create_subscription<VehicleLocalPosition>(
    t_local_position_, qos, [this](VehicleLocalPosition::SharedPtr m) {
      health_.position_received = true;
      health_.xy_valid = m->xy_valid;
      health_.z_valid = m->z_valid;
      health_.v_xy_valid = m->v_xy_valid;
      health_.v_z_valid = m->v_z_valid;
    });
  failsafe_sub_ = create_subscription<FailsafeFlags>(
    t_failsafe_flags_, qos, [this](FailsafeFlags::SharedPtr m) {
      health_.failsafe_reasons = failsafeReasons(*m);
      // Flags already set before the controller flies (no RC or GCS in SITL, the OFFBOARD
      // signal outside OFFBOARD) are not what makes PX4 take over later: kept to tell the
      // new ones apart. Taken before the flight only: in flight a flags message may come
      // just before the vehicle_status that reports the failsafe it set.
      if (!health_.failsafe && (state_ == State::PRE_OFFBOARD || state_ == State::TAKEOFF)) {
        normal_flags_ = health_.failsafe_reasons;
      }
    });
}

void ControllerServer::mapCallback(std::shared_ptr<const uav_nav_core::VoxelMap> map)
{
  if (map && map->snapshot) {
    map_ = map->snapshot;
    last_map_time_ = now();
  }
}

void ControllerServer::acceptPath(const std::shared_ptr<GoalHandle> & gh)
{
  const auto goal = gh->get_goal();
  const auto reject = [&gh](uint16_t code, const std::string & msg) {
      auto r = std::make_shared<FollowPath::Result>();
      r->error_code = code;
      r->error_msg = msg;
      gh->abort(r);
    };
  // PX4 took over a moment ago and the reason is still pending: end that path now.
  if (failsafe_report_deadline_) {reportFailsafe(now(), true);}
  if (state_ != State::HOVER && state_ != State::FOLLOW_PATH) {
    // While the pilot or PX4 flies it, say so: the navigator ends the navigation then.
    if (pilot_override_ && last_takeover_) {
      reject(last_takeover_code_, *last_takeover_);
    } else {
      reject(FollowPath::Result::NOT_AIRBORNE, "vehicle is not hovering or following a path");
    }
    return;
  }
  if (const auto why = cannotNavigate(health_)) {
    reject(FollowPath::Result::VEHICLE_NOT_READY, *why);
    return;
  }
  if (!goal->path.header.frame_id.empty() && goal->path.header.frame_id != map_frame_) {
    reject(FollowPath::Result::INVALID_PATH, "path must be in " + map_frame_);
    return;
  }
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(goal->path.poses.size());
  for (const auto & ps : goal->path.poses) {
    const Eigen::Vector3d p(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z);
    if (!p.allFinite()) {
      reject(FollowPath::Result::INVALID_PATH, "path has non-finite points");
      return;
    }
    pts.push_back(p);
  }
  if (pts.empty()) {
    reject(FollowPath::Result::INVALID_PATH, "empty path");
    return;
  }

  finishGoal(false, FollowPath::Result::REPLACED, "replaced by a newer path");
  goal_ = gh;
  goal_final_ = goal->final;
  if (!startPath(pts)) {
    if (goal_final_) {
      RCLCPP_INFO(get_logger(), "GOAL REACHED (already there)");
      finishGoal(true, FollowPath::Result::NONE, "");
    } else {
      finishGoal(false, FollowPath::Result::INVALID_PATH, "degenerate intermediate segment");
    }
    enterHover(hold_position_);
  }
}

void ControllerServer::replanStart(
  const std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Request> req,
  std::shared_ptr<uav_nav_msgs::srv::GetReplanStart::Response> res)
{
  Eigen::Vector3d start = hold_position_;
  res->following = state_ == State::FOLLOW_PATH && following() && !stop_and_hover_;
  if (res->following) {
    // Plan from where the reference will be when the plan arrives (it keeps moving
    // meanwhile), but not beyond the point where it has to stop.
    double s = path_->length();
    if (!req->from_end) {
      s = std::clamp(
        ref_.s + ref_.v * std::max(0.0, req->lookahead_time), ref_.s,
        std::max(ref_.s, stopArcLength()));
    }
    replan_from_ = std::make_pair(path_version_, s);
    start = path_->position(s);
  }
  res->start.x = start.x();
  res->start.y = start.y();
  res->start.z = start.z();
}

// ============================================================================
// Control loop / state machine (runs at rate_hz)
// ============================================================================

void ControllerServer::controlLoop()
{
  if (!odom_received_) {
    publishState(false);  // WAIT_FOR_ODOM, so the navigator knows the controller is up
    return;
  }

  const rclcpp::Time t_now = now();
  const double dt = last_tick_ ? std::clamp((t_now - *last_tick_).seconds(), 0.0, 0.2) : 0.0;
  last_tick_ = t_now;
  tick_dt_ = dt;

  // The pilot (mode switch, disarm) or PX4's failsafe took over: stop commanding the path.
  if (state_ == State::LANDING) {updateLanding(t_now);}
  if (status_received_ && state_ != State::WAIT_FOR_ODOM && state_ != State::LANDING &&
    state_ != State::PRE_OFFBOARD && (!inControlMode() || !isArmed()))
  {
    if (health_.failsafe) {
      // PX4 flies the vehicle now. The failsafe flags naming the cause may come a moment
      // after the mode change: the path ends with them, within failsafe_report_time.
      failsafe_report_deadline_ = t_now + rclcpp::Duration::from_seconds(kFailsafeReportTime);
      reportFailsafe(t_now);
    } else {
      const std::string why = "vehicle left " + modeLabel() + " or disarmed";
      RCLCPP_WARN(get_logger(), "%s: path aborted", why.c_str());
      finishGoal(false, FollowPath::Result::PILOT_OVERRIDE, why);
      last_takeover_ = why;
      last_takeover_code_ = FollowPath::Result::PILOT_OVERRIDE;
    }
    clearPath();
    hold_position_ = position_;
    hold_yaw_ = yaw_;
    offboard_counter_ = 0;
    // Never fight the pilot: no automatic OFFBOARD/arm requests until the vehicle is disarmed.
    pilot_override_ = isArmed();
    state_ = State::PRE_OFFBOARD;
  }
  if (pilot_override_ && status_received_ && !isArmed()) {pilot_override_ = false;}

  if (failsafe_report_deadline_) {reportFailsafe(t_now);}

  // A canceled goal: brake along the path, then hover (followTrajectory ends the goal).
  if (goal_ && goal_->is_canceling() && !stop_and_hover_) {
    if (state_ == State::FOLLOW_PATH && following()) {
      const double stop = ref_.s + follower_->stoppingDistance(ref_);
      brake_s_ = brake_s_ ? std::min(*brake_s_, stop) : stop;
      stop_and_hover_ = true;
      RCLCPP_INFO(get_logger(), "Path canceled: stopping along the path, then hovering");
    } else {
      finishGoal(false, FollowPath::Result::CANCELED, "canceled", true);
    }
  }

  if (!externalMode()) {publishOffboardControlMode();}  // must be streamed continuously (> 2 Hz)
  checkNavigationHealth();
  // Whether a flight may start: auto_arm, and in the external mode PX4's own arming check.
  not_ready_ = notReadyToFly(health_, min_battery_to_fly_, refuse_battery_warning_);
  if (px4_mode_) {px4_mode_->setNotReady(not_ready_);}
  updateDodge(t_now, dt);

  switch (state_) {
    case State::WAIT_FOR_ODOM:
      hold_position_ = position_;
      hold_yaw_ = yaw_;
      offboard_counter_ = 0;
      state_ = State::PRE_OFFBOARD;
      [[fallthrough]];

    case State::PRE_OFFBOARD: {
      // Hold where the vehicle is while someone else flies it (disarmed, the pilot, PX4's
      // Takeoff mode): that is the first setpoint PX4 gets when the mode is selected.
      if (!isArmed() || !inControlMode()) {hold_position_ = position_; hold_yaw_ = yaw_;}
      publishSetpoint(hold_position_, hold_yaw_);
      ++offboard_counter_;
      // When the mode may be requested: see mayEngage (px4_link.hpp). Flying already in
      // another mode, the external mode takes over in the air.
      EngageState engage;
      engage.external_mode = externalMode();
      engage.registered = externalMode() && px4_mode_->registered();
      engage.setpoints_streamed = offboard_counter_;
      engage.armed = status_received_ && isArmed();
      engage.airborne = airborneByLandDetector();
      engage.taking_off = nav_state_ == VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
      engage.failsafe = health_.failsafe;
      const bool can_engage = mayEngage(engage);
      // Armed by the pilot after a landing through ~/land: flying again, as asked.
      if (status_received_ && isArmed()) {on_ground_hold_ = false;}
      if (auto_arm_ && !pilot_override_ && !on_ground_hold_ && status_received_ && can_engage) {
        if (not_ready_ && !isArmed()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "Not arming: %s", not_ready_->c_str());
        } else {
          engageModeAndArm();
        }
      }
      if (on_ground_hold_ && auto_arm_ && !pilot_override_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 30000, "Landed: on the ground until a takeoff is asked for");
      } else if (!auto_arm_ || pilot_override_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Streaming setpoints: switch to %s and arm from the RC/GCS (or set auto_arm)",
          modeLabel().c_str());
      }
      // Armed on the ground: forget what the lidar saw there (both interfaces; in the
      // external mode PX4's Takeoff mode flies before the controller's mode is back).
      if (status_received_ && isArmed() && !was_armed_ && !airborneByLandDetector()) {
        // Home: where it first armed on the ground (where a low battery brings it back to);
        // a takeoff after landing at a goal does not move it.
        if (!home_) {home_ = position_;}
        if (reset_map_on_takeoff_) {requestMapReset();}
      }
      was_armed_ = status_received_ && isArmed();
      if (status_received_ && inControlMode() && isArmed()) {
        last_takeover_.reset();
        if (externalMode() && !airborneByLandDetector()) {
          // The mode's executor switches to PX4's Takeoff mode now; the controller takes
          // over in the air, when the mode is back.
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Armed: waiting for PX4's takeoff");
        } else if (airborneByLandDetector()) {
          RCLCPP_INFO(get_logger(), "Airborne in %s: hovering", modeLabel().c_str());
          enterHover(position_);
        } else {
          hold_position_ = position_ + Eigen::Vector3d(0, 0, takeoff_altitude_);
          RCLCPP_INFO(get_logger(), "Taking off to %.1f m", takeoff_altitude_);
          state_ = State::TAKEOFF;
        }
      }
      break;
    }

    case State::TAKEOFF:
      publishSetpoint(hold_position_, hold_yaw_);
      if ((position_ - hold_position_).norm() < acceptance_radius_) {
        RCLCPP_INFO(get_logger(), "Takeoff complete");
        enterHover(hold_position_);
      }
      break;

    case State::HOVER:
      escapeIfOccupied();
      publishSetpoint(hold_position_, hold_yaw_);
      break;

    case State::LANDING:
      // Until PX4 is in its Land mode, hold here (updateLanding asks for it again).
      if (inControlMode()) {publishSetpoint(hold_position_, hold_yaw_);}
      break;

    case State::FOLLOW_PATH:
      followPath(dt);
      break;
  }

  if (goal_ && ++feedback_counter_ % 2 == 0) {publishFeedback();}
  publishState(false);
}

void ControllerServer::enterHover(const Eigen::Vector3d & p)
{
  hold_position_ = p;
  clearPath();
  state_ = State::HOVER;
  publishState(true);
}

void ControllerServer::clearPath()
{
  path_.reset();
  ++path_version_;
  ref_.s = ref_.v = ref_.a = 0.0;
  brake_s_.reset();
  blocked_ = false;
  stop_and_hover_ = false;
  replan_from_.reset();
}

// Checks the remaining part of the path against the latest map; brakes before a block.
void ControllerServer::blockCheck()
{
  if (state_ != State::FOLLOW_PATH || !following() || !goal_ || blocked_ || stop_and_hover_) {
    return;
  }
  // The map plus the moving objects: where they will be while the reference may get to each
  // point (timed), or swept over the whole prediction horizon.
  std::vector<Eigen::AlignedBox3d> boxes;
  uav_nav_core::MovingObjects moving;
  if (obstacles_sub_ && timed_obstacles_) {
    moving = obstacles_sub_->moving(
      now(), obstacles_timeout_, prediction_time_, obstacle_margin_, arrival_);
  } else if (obstacles_sub_) {
    boxes = obstacles_sub_->boxes(now(), obstacles_timeout_, prediction_time_, obstacle_margin_);
  }
  if (!map_ && boxes.empty() && moving.empty()) {return;}
  uav_nav_core::CollisionWorld world(map_, robot_size_, std::move(boxes));
  world.setMoving(std::move(moving));
  // While a dodge has the vehicle off the path, the moving objects are checked where it is:
  // the dodge keeps it clear of them there, and the path itself may run through one (the
  // ball it dodged under) without the vehicle being in its way.
  const Eigen::Vector3d off = dodge_offset_;
  const auto free_at = [&](double s) {
      const Eigen::Vector3d p = path_->position(s);
      if (off.norm() < 0.05) {return world.isFreeAt(p, s - ref_.s);}
      return world.isStaticFree(p) && world.isFreeAt(p + off, s - ref_.s);
    };
  // Sample the rest of the path from the reference. Right after a replan next to a wall the
  // reference can lie inside the inflated robot box while the path leads out of it: up to
  // stop_margin of such leading in-collision path is tolerated. A block is a collision after
  // the path has been free, or a leading collision that does not end within stop_margin.
  const double step = std::max(check_resolution_, 0.05);
  std::optional<double> s_block;
  bool seen_free = false;
  for (double s = ref_.s; s <= path_->length() + 1e-9; s += step) {
    if (free_at(s)) {
      seen_free = true;
    } else if (seen_free || s - ref_.s > stop_margin_) {
      s_block = seen_free ? s : ref_.s;
      break;
    }
  }
  if (s_block) {
    const double brake = std::max(ref_.s, *s_block - stop_margin_);
    brake_s_ = brake_s_ ? std::min(*brake_s_, brake) : brake;
    blocked_ = true;
    blocked_s_ = *s_block;
    const bool by_moving = world.isStaticFree(path_->position(*s_block));
    blocks_by_moving_objects_ += by_moving;
    RCLCPP_WARN(
      get_logger(), "Path blocked %.1f m ahead%s: braking, replan needed",
      std::max(0.0, *s_block - ref_.s), by_moving ? " by a moving object" : "");
    publishFeedback();
  }
}

bool ControllerServer::startPath(const std::vector<Eigen::Vector3d> & waypoints)
{
  std::vector<Eigen::Vector3d> pts;
  if (state_ == State::FOLLOW_PATH && following()) {
    // Splice: keep the reference where it is and continue along the old (free) path to the
    // replan start, then the new path. If the reference already passed the replan start (or
    // the path did not come from a get_replan_start answer on this path), join the new path
    // at the point closest to the reference instead. Speed, acceleration and yaw carry over.
    const Eigen::Vector3d ref = path_->position(ref_.s);
    const bool known = replan_from_ && replan_from_->first == path_version_;
    if (known && ref_.s <= replan_from_->second + 1e-6) {
      pts = path_->slice(ref_.s, replan_from_->second);
      pts.insert(pts.end(), waypoints.begin() + (waypoints.size() > 1 ? 1 : 0), waypoints.end());
    } else {
      const uav_nav_core::ArcLengthPath fresh(waypoints);
      pts.push_back(ref);
      const auto rest = fresh.slice(fresh.project(ref), fresh.length());
      pts.insert(pts.end(), rest.begin(), rest.end());
    }
  } else {
    // From hover: start at rest at the hold point so the reference does not jump.
    pts.push_back(hold_position_);
    pts.insert(pts.end(), waypoints.begin(), waypoints.end());
    ref_ = uav_nav_core::Reference{};
    ref_.yaw = hold_yaw_;
  }
  auto path = std::make_shared<const uav_nav_core::ArcLengthPath>(pts);
  path_.reset();
  ++path_version_;
  ref_.s = 0.0;
  brake_s_.reset();
  blocked_ = false;
  stop_and_hover_ = false;
  replan_from_.reset();
  if (path->empty()) {return false;}
  path_ = std::move(path);
  follower_->setPath(path_);
  clearance_cap_ = std::numeric_limits<double>::infinity();
  if (clearance_per_metre_ > 0.0 && map_) {
    // Slower where the path runs close to obstacles.
    const uav_nav_core::CollisionWorld world(map_, robot_size_, {}, 0.0);
    std::vector<double> caps;
    caps.reserve(path_->points().size());
    double lowest = std::numeric_limits<double>::infinity();
    for (const auto & p : path_->points()) {
      caps.push_back(clearance_min_speed_ + clearance_per_metre_ * world.clearance(p));
      lowest = std::min(lowest, caps.back());
    }
    follower_->setSpeedCaps(caps);
    clearance_cap_ = lowest;
  }
  state_ = State::FOLLOW_PATH;
  publishTrajectory();
  publishState(true);
  char cap[64] = "";
  if (std::isfinite(clearance_cap_)) {
    std::snprintf(cap, sizeof(cap), ", near obstacles down to %.2f m/s", clearance_cap_);
  }
  RCLCPP_INFO(
    get_logger(), "Following path: %.1f m, %zu points, entry speed %.2f m/s%s%s", path_->length(),
    path_->points().size(), ref_.v, cap, goal_final_ ? "" : " (more segments follow)");
  return true;
}

// Unknown space is not assumed free at speed: the stop point stays before the first part of
// the path ahead whose robot box the sensors have seen less than min_fraction of, so the
// follower's braking profile keeps the vehicle able to stop in seen space. It is at least
// `lead` ahead of the reference, so the vehicle still moves into unseen space, at the speed
// that can stop within lead (a crawl), until the sensors see it. The front camera faces the
// way of travel (the follower turns the nose first), so what is ahead gets seen.
double ControllerServer::stopBeforeUnseen(double s_stop)
{
  unseen_s_.reset();
  ++ticks_following_;
  if (!seen_enabled_ || !map_ || !map_->tracksSeen()) {return s_stop;}
  const uav_nav_core::CollisionWorld world(map_, robot_size_);
  const double s0 = ref_.s + seen_lead_;
  if (s0 >= s_stop) {return s_stop;}
  const double s1 = std::min(s_stop, ref_.s + seen_check_distance_);
  const double step = std::max(check_resolution_, 0.05);
  unseen_s_ = uav_nav_core::firstUnseen(world, *path_, s0, s1, step, seen_min_fraction_);
  // Climbing steeply into it: up to climb_lead ahead (the lidar's blind cone above it).
  constexpr double kSteep = 0.7071;  // sin 45 deg
  const double s_climb = ref_.s + seen_climb_lead_;
  if (unseen_s_ && *unseen_s_ < s_climb && path_->tangent(*unseen_s_).z() > kSteep) {
    unseen_s_ = uav_nav_core::firstUnseen(
      world, *path_, std::min(s_climb, s1), s1, step, seen_min_fraction_);
    if (unseen_s_ && *unseen_s_ < s_climb + 1e-9) {
      unseen_s_ = std::max(*unseen_s_, std::min(s_climb, s_stop));
    }
  }
  if (!unseen_s_ || *unseen_s_ >= s_stop) {return s_stop;}
  // Braking for it now (it is within the distance the speed needs to stop)?
  if (*unseen_s_ - ref_.s < follower_->stoppingDistance(ref_) + seen_lead_) {
    ++ticks_unseen_limited_;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "Slowing down: unseen space %.1f m ahead",
      *unseen_s_ - ref_.s);
  }
  return *unseen_s_;
}

// The follower plugin moves the reference along the path (up to the stop point) and gives
// the setpoint; this server sends it and decides when the path is done.
void ControllerServer::followPath(double dt)
{
  if (!following()) {
    finishGoal(false, FollowPath::Result::INVALID_PATH, "no path to follow");
    enterHover(position_);
    return;
  }
  const double s_stop = stopBeforeUnseen(std::min(stopArcLength(), path_->length()));
  // Where the vehicle is without the dodge and the safety filter: being moved aside is not the
  // vehicle lagging.
  const auto sp =
    follower_->update(ref_, s_stop, position_ - dodge_offset_ - safety_offset_, dt);
  publishSetpoint(sp.position, sp.yaw, sp.velocity, sp.acceleration);
  hold_position_ = sp.position;
  hold_yaw_ = sp.yaw;

  const bool stopped = ref_.s >= s_stop - 1e-6;
  if (goal_final_ && !stop_and_hover_ && ref_.s >= path_->length() - 1e-6 &&
    (position_ - path_->end()).norm() < acceptance_radius_)
  {
    RCLCPP_INFO(get_logger(), "GOAL REACHED");
    const Eigen::Vector3d end = path_->end();
    finishGoal(true, FollowPath::Result::NONE, "");
    enterHover(end);
  } else if (stop_and_hover_ && stopped) {
    enterHover(sp.position);
    finishGoal(false, FollowPath::Result::CANCELED, "canceled", true);
  }
}

void ControllerServer::finishGoal(bool success, uint16_t code, const std::string & msg, bool canceled)
{
  if (!goal_) {return;}
  const auto gh = std::move(goal_);
  goal_.reset();
  if (!gh->is_active()) {return;}
  auto r = std::make_shared<FollowPath::Result>();
  r->error_code = code;
  r->error_msg = msg;
  if (success) {
    gh->succeed(r);
  } else if (canceled && gh->is_canceling()) {
    gh->canceled(r);
  } else {
    gh->abort(r);
  }
}

void ControllerServer::publishFeedback()
{
  if (!goal_ || !goal_->is_executing()) {return;}
  auto fb = std::make_shared<FollowPath::Feedback>();
  const bool moving = state_ == State::FOLLOW_PATH && following();
  fb->distance_remaining = moving ? std::max(0.0, path_->length() - ref_.s) : 0.0;
  fb->speed = moving ? ref_.v : 0.0;
  fb->blocked = blocked_;
  fb->blocked_distance = blocked_ && moving ? std::max(0.0, blocked_s_ - ref_.s) : 0.0;
  goal_->publish_feedback(fb);
}

void ControllerServer::publishState(bool force)
{
  const rclcpp::Time t = now();
  if (!force && state_ == last_published_state_ && last_state_publish_ &&
    (t - *last_state_publish_).seconds() < 0.5)
  {
    return;
  }
  last_state_publish_ = t;
  last_published_state_ = state_;
  State msg;
  msg.header.frame_id = map_frame_;
  msg.header.stamp = t;
  msg.state = state_;
  msg.position.x = position_.x();
  msg.position.y = position_.y();
  msg.position.z = position_.z();
  msg.hold_position.x = hold_position_.x();
  msg.hold_position.y = hold_position_.y();
  msg.hold_position.z = hold_position_.z();
  msg.home_set = home_.has_value();
  if (home_) {
    msg.home.x = home_->x();
    msg.home.y = home_->y();
    msg.home.z = home_->z();
  }
  msg.on_ground_hold = on_ground_hold_;
  msg.battery_valid = health_.battery_received && health_.battery_remaining >= 0.f;
  msg.battery_remaining = msg.battery_valid ? health_.battery_remaining : 0.f;
  msg.battery_warning = health_.battery_received ? health_.battery_warning : 0;
  state_pub_->publish(msg);
}

void ControllerServer::publishTrajectory()
{
  nav_msgs::msg::Path path;
  path.header.frame_id = map_frame_;
  path.header.stamp = now();
  if (!path_) {return;}
  for (const auto & p : path_->points()) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = p.x();
    ps.pose.position.y = p.y();
    ps.pose.position.z = p.z();
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
  }
  traj_pub_->publish(path);
}

void ControllerServer::requestMapReset()
{
  if (!reset_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "%s is not available: map not reset", reset_service_.c_str());
    return;
  }
  reset_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
}

void ControllerServer::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  static const char * kStates[] = {
    "WAIT_FOR_ODOM", "PRE_OFFBOARD", "TAKEOFF", "HOVER", "FOLLOW_PATH", "LANDING"};
  const rclcpp::Time t = now();
  const auto age = [&t](const std::optional<rclcpp::Time> & s) {
      return s ? (t - *s).seconds() : -1.0;
    };
  const double odom_age = age(last_odom_time_), status_age = age(last_status_time_);
  const double map_age = age(last_map_time_);
  const bool airborne =
    state_ == State::TAKEOFF || state_ == State::HOVER || state_ == State::FOLLOW_PATH;
  const bool active = get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  const std::string state = state_ < 6 ? kStates[state_] : std::to_string(state_);

  if (!active) {
    stat.summary(DiagnosticStatus::WARN, "inactive: no setpoints, PX4 fails over");
  } else if (!last_odom_time_) {
    stat.summary(DiagnosticStatus::WARN, "waiting for odometry on " + t_odom_);
  } else if (odom_age > odom_timeout_) {
    stat.summaryf(
      airborne ? DiagnosticStatus::ERROR : DiagnosticStatus::WARN,
      "odometry is %.2f s old", odom_age);
  } else if (!last_status_time_ || status_age > status_timeout_) {
    stat.summary(DiagnosticStatus::WARN, "no vehicle status on " + t_status_);
  } else if (externalMode() && !px4_mode_->registered()) {
    stat.summary(DiagnosticStatus::WARN, "PX4 mode '" + mode_name_ + "' not registered yet");
  } else if (airborne && health_.failsafe) {
    stat.summary(DiagnosticStatus::ERROR, "PX4 failsafe: " + join(takeoverReasons()));
  } else if (airborne && cannotNavigate(health_)) {
    stat.summary(DiagnosticStatus::ERROR, "PX4 has " + *cannotNavigate(health_));
  } else if (pilot_override_) {
    stat.summary(
      DiagnosticStatus::WARN, "not commanding until disarmed: " +
      (last_takeover_ ? *last_takeover_ : std::string("pilot override")));
  } else if (!airborne && not_ready_) {
    stat.summary(DiagnosticStatus::WARN, "not ready to fly: " + *not_ready_);
  } else if (!airborne && !commands_.refusals().empty()) {
    stat.summary(DiagnosticStatus::WARN, "PX4 refused " + join(commands_.refusals()));
  } else if (state_ == State::FOLLOW_PATH && !last_map_time_) {
    stat.summary(DiagnosticStatus::WARN, "following a path without a map");
  } else if (state_ == State::FOLLOW_PATH && map_age > map_timeout_) {
    stat.summaryf(DiagnosticStatus::WARN, "following a path on a map %.1f s old", map_age);
  } else if (blocked_) {
    stat.summary(DiagnosticStatus::OK, "braking before a blocked section");
  } else {
    stat.summary(DiagnosticStatus::OK, state);
  }

  stat.add("state", state);
  stat.add("PX4 interface", px4_interface_);
  if (externalMode()) {
    const auto id = px4_mode_->modeId();
    stat.add("mode", mode_name_ + (id ? " (nav_state " + std::to_string(*id) + ")" : " (not registered)"));
  }
  stat.add("in control mode", inControlMode() ? "true" : "false");
  stat.addf("nav_state", "%u", nav_state_);
  if (health_.battery_received) {
    stat.addf("battery remaining", "%.0f %%", 100.0 * health_.battery_remaining);
    stat.addf("battery warning", "%u", health_.battery_warning);
  }
  if (health_.land_received) {stat.add("landed", health_.landed ? "true" : "false");}
  stat.add("PX4 failsafe", health_.failsafe ? "true" : "false");
  if (!health_.failsafe_reasons.empty()) {stat.add("failsafe flags", join(health_.failsafe_reasons));}
  if (const auto why = cannotNavigate(health_)) {stat.add("estimator", *why);}
  if (not_ready_) {stat.add("not ready to fly", *not_ready_);}
  if (!commands_.refusals().empty()) {stat.add("command refusals", join(commands_.refusals()));}
  if (last_takeover_) {stat.add("last takeover", *last_takeover_);}
  stat.add("armed", isArmed() ? "true" : "false");
  stat.add("path follower", follower_type_);
  stat.addf("odometry age [s]", "%.3f", odom_age);
  stat.addf("vehicle status age [s]", "%.2f", status_age);
  stat.addf("map age [s]", "%.2f", map_age);
  if (obstacles_sub_ && obstacles_sub_->enabled()) {
    stat.addf("moving objects now", "%zu", obstacles_sub_->latest(t, obstacles_timeout_).size());
    stat.addf("blocks by moving objects (total)", "%zu", blocks_by_moving_objects_);
    stat.addf("dodges (total)", "%zu", dodges_);
    if (safety_enabled_) {
      stat.addf("safety filter episodes (total)", "%zu", safety_episodes_);
      stat.addf("safety filter ticks active / infeasible", "%zu / %zu", safety_ticks_, safety_infeasible_ticks_);
      stat.addf(
        "safety filter offset now [m]", "%.2f %.2f %.2f", safety_offset_.x(), safety_offset_.y(),
        safety_offset_.z());
    }
  stat.addf("escapes (total)", "%zu", escapes_);
  if (ticks_following_ > 0) {
    stat.addf(
      "slowed for unseen space [% of path time]", "%.1f",
      100.0 * static_cast<double>(ticks_unseen_limited_) / static_cast<double>(ticks_following_));
  }
    stat.addf(
      "dodge now [m]", "%.2f %.2f %.2f", dodge_offset_.x(), dodge_offset_.y(), dodge_offset_.z());
  }
  stat.addf("position", "%.2f %.2f %.2f", position_.x(), position_.y(), position_.z());
  stat.addf("hold position", "%.2f %.2f %.2f", hold_position_.x(), hold_position_.y(), hold_position_.z());
  stat.add("goal active", goal_ ? "true" : "false");
  if (state_ == State::FOLLOW_PATH && following()) {
    stat.addf("speed [m/s]", "%.2f", ref_.v);
    stat.addf("distance remaining [m]", "%.2f", std::max(0.0, path_->length() - ref_.s));
    stat.add("blocked", blocked_ ? "true" : "false");
    if (unseen_s_) {stat.addf("unseen space ahead [m]", "%.1f", *unseen_s_ - ref_.s);}
  }
}

// ============================================================================
// PX4 helpers
// ============================================================================

bool ControllerServer::isOffboard() const
{
  return nav_state_ == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

bool ControllerServer::isArmed() const
{
  return arming_state_ == VehicleStatus::ARMING_STATE_ARMED;
}

void ControllerServer::reportFailsafe(const rclcpp::Time & t, bool now)
{
  const auto reasons = takeoverReasons();
  if (reasons.empty() && !now && t < *failsafe_report_deadline_) {return;}  // flags may follow
  failsafe_report_deadline_.reset();
  std::string why;
  if (!reasons.empty()) {
    why = "PX4 failsafe: " + join(reasons);
  } else {
    // Not every trigger has a flag (PX4's distance-aware return, for one): give the battery
    // level for context, without calling it the cause.
    why = "PX4 failsafe, no failsafe flag set";
    if (health_.battery_received && health_.battery_remaining >= 0.f) {
      why += " (battery at " +
        std::to_string(static_cast<int>(100.f * health_.battery_remaining + 0.5f)) + " %)";
    }
    why += ": see the PX4 console or QGroundControl";
  }
  RCLCPP_ERROR(get_logger(), "%s took over: path aborted", why.c_str());
  finishGoal(false, FollowPath::Result::FAILSAFE, why);
  last_takeover_ = why;
  last_takeover_code_ = FollowPath::Result::FAILSAFE;
}

std::vector<std::string> ControllerServer::takeoverReasons() const
{
  // The failsafe flags set now that were not while flying normally, and what this server
  // sees itself (FailsafeFlags may arrive after the mode change it caused).
  std::vector<std::string> out;
  for (const auto & f : health_.failsafe_reasons) {
    if (std::find(normal_flags_.begin(), normal_flags_.end(), f) == normal_flags_.end()) {
      out.push_back(f);
    }
  }
  const auto add = [&out](const std::string & r) {
      if (std::find(out.begin(), out.end(), r) == out.end()) {out.push_back(r);}
    };
  if (health_.battery_received && health_.battery_warning >= BatteryStatus::WARNING_LOW &&
    health_.battery_warning != BatteryStatus::WARNING_CHARGING)
  {
    static const char * kLevels[] = {"", "low", "critical", "emergency", "failed"};
    add(std::string("battery ") +
      (health_.battery_warning <= 4 ? kLevels[health_.battery_warning] : "unhealthy") +
      " (" + std::to_string(static_cast<int>(100.f * health_.battery_remaining + 0.5f)) + " %)");
  }
  if (const auto why = cannotNavigate(health_)) {add(*why);}
  return out;
}

bool ControllerServer::inControlMode() const
{
  if (!externalMode()) {return isOffboard();}
  const auto id = px4_mode_->modeId();
  return id && nav_state_ == *id;
}

bool ControllerServer::airborneByLandDetector() const
{
  // PX4's land detector when it reports, the altitude otherwise.
  if (health_.land_received) {return !health_.landed;}
  return position_.z() > min_altitude_;
}

std::string ControllerServer::modeLabel() const
{
  return externalMode() ? "mode '" + mode_name_ + "'" : std::string("OFFBOARD");
}

void ControllerServer::checkNavigationHealth()
{
  const bool flying = state_ == State::HOVER || state_ == State::FOLLOW_PATH;
  if (!flying) {return;}
  const auto why = cannotNavigate(health_);
  if (!why) {return;}
  // Without a position estimate the path cannot be flown; PX4's failsafe takes over too.
  if (goal_ || following()) {
    RCLCPP_ERROR(get_logger(), "PX4 has %s: path aborted, holding", why->c_str());
    finishGoal(false, FollowPath::Result::VEHICLE_NOT_READY, *why);
    enterHover(position_);
  }
}

void ControllerServer::publishOffboardControlMode()
{
  OffboardControlMode msg{};
  msg.position = true;
  msg.velocity = false;
  msg.acceleration = false;
  msg.attitude = false;
  msg.body_rate = false;
  msg.timestamp = px4Timestamp();
  offboard_pub_->publish(msg);
}

void ControllerServer::escapeIfOccupied()
{
  // A dodge is already moving the vehicle out of a moving object's way.
  if (!escape_enabled_ || !map_ || dodge_offset_.norm() > 0.05 || safety_offset_.norm() > 0.05) {
    return;
  }
  // The robot box grown by the trigger margin: react before the object touches the vehicle.
  // Only what is in the map: unseen space under an overhang (the planner's rule) has not come
  // into the vehicle's space.
  const uav_nav_core::CollisionWorld world(
    map_, robot_size_ + Eigen::Vector3d::Constant(2.0 * escape_trigger_margin_), {}, 0.0);
  // Something that came in: the box was free at this hold point first. Right after takeoff
  // the map around the vehicle is still filling in (and the lidar's own blind spots with
  // it); what is there from the start of a hover did not come at the vehicle.
  if (!escape_hold_.allFinite() || (hold_position_ - escape_hold_).norm() > 0.05) {
    escape_hold_ = hold_position_;
    escape_armed_ = false;
  }
  if (world.isFree(hold_position_)) {
    escape_armed_ = true;
    return;
  }
  if (!escape_armed_) {return;}
  const double top = dodge_ceiling_ > 0.0 ? dodge_ceiling_ : hold_position_.z() + escape_max_distance_;
  const auto out = uav_nav_core::findWayOut(
    world, hold_position_, escape_max_distance_, escape_margin_, min_altitude_, top);
  if (!out) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Something is in the vehicle's space and no way out within %.1f m", escape_max_distance_);
    return;
  }
  ++escapes_;
  RCLCPP_WARN(
    get_logger(), "Something came into the vehicle's space: moving %.1f m %s out of it",
    out->distance, out->up ? "up" : "aside");
  hold_position_ = out->position;
  publishState(true);
}

void ControllerServer::updateDodge(const rclcpp::Time & t, double dt)
{
  const Eigen::Vector3d before = dodge_offset_;
  const bool flying = state_ == State::HOVER || state_ == State::FOLLOW_PATH;
  auto back = [&](double speed) {
      const double n = dodge_offset_.norm();
      dodge_offset_ *= n > 1e-9 ? std::max(0.0, n - speed * dt) / n : 0.0;
    };
  if (!dodge_enabled_ || !flying || !obstacles_sub_ || !obstacles_sub_->enabled()) {
    // Back gently if a dodge was cut short (landing, pilot takeover: then it is reset).
    if (!flying) {dodge_offset_.setZero();}
    back(dodge_descent_rate_);
    dodge_velocity_ = dt > 0.0 ? Eigen::Vector3d((dodge_offset_ - before) / dt) : Eigen::Vector3d::Zero();
    return;
  }
  // Where the vehicle is told to be without the dodge.
  const Eigen::Vector3d base = state_ == State::FOLLOW_PATH && following() ?
    path_->position(ref_.s) : hold_position_;
  double age = 0.0;
  std::vector<DodgeObject> objects;
  for (const auto & o : obstacles_sub_->latest(t, obstacles_timeout_, &age)) {
    DodgeObject d;
    d.centre = o.position + o.velocity * age;
    d.half = 0.5 * o.size.cwiseAbs() + Eigen::Vector3d::Constant(std::max(obstacle_margin_, 0.0));
    d.velocity = o.velocity;
    d.floating = o.floating;
    objects.push_back(d);
  }
  DodgeSettings ds;
  ds.half = 0.5 * robot_size_ + Eigen::Vector3d::Constant(dodge_margin_);
  ds.horizon = dodge_horizon_;
  ds.speed = dodge_climb_rate_;
  ds.return_speed = dodge_descent_rate_;
  ds.delay = dodge_delay_;
  ds.floor = min_altitude_;
  ds.ceiling = dodge_ceiling_;
  std::optional<uav_nav_core::CollisionWorld> world;
  if (map_) {world.emplace(map_, robot_size_);}
  const auto c = chooseDodge(
    base, dodge_offset_, dodge_target_, objects, ds,
    [&](const Eigen::Vector3d & p) {return !world || world->isFree(p);});
  if (c.threat) {
    if (dodge_offset_.norm() < 0.05 && (c.target - dodge_offset_).norm() > 0.05) {
      ++dodges_;
      const Eigen::Vector3d m = c.target - dodge_offset_;
      RCLCPP_WARN(
        get_logger(), "Moving object coming at the vehicle: moving %.1f m %s out of its way "
        "(clearance %.2f m)", m.norm(),
        std::abs(m.z()) >= m.head<2>().norm() ? (m.z() > 0.0 ? "up" : "down") : "aside",
        c.clearance);
    }
    dodge_target_ = c.target;
    const Eigen::Vector3d step = c.target - dodge_offset_;
    const double n = step.norm(), most = dodge_climb_rate_ * dt;
    dodge_offset_ += n > most ? Eigen::Vector3d(step * (most / n)) : step;
    last_threat_ = t;
  } else if (!c.here_free) {
    // The path moved on to where the vehicle, kept aside, would hit something: back now.
    dodge_target_.setZero();
    back(dodge_climb_rate_);
  } else if (!c.back_ok) {
    dodge_target_ = dodge_offset_;  // hold: going back would meet it
  } else if (!last_threat_ || (t - *last_threat_).seconds() > dodge_hold_time_) {
    dodge_target_.setZero();
    back(dodge_descent_rate_);
  }
  dodge_velocity_ = dt > 0.0 ? Eigen::Vector3d((dodge_offset_ - before) / dt) : Eigen::Vector3d::Zero();
}

Eigen::Vector3d ControllerServer::safetyFilter(const Eigen::Vector3d & v_base, double dt)
{
  // The moving objects, each grown by its margin, the vehicle's half size and the filter's
  // margin; one not flying reaches down to the ground (as for the dodge).
  std::vector<BarrierBox> boxes;
  const Eigen::Vector3d grow = 0.5 * robot_size_ + Eigen::Vector3d::Constant(safety_margin_);
  double age = 0.0;
  if (obstacles_sub_) {
    for (const auto & o : obstacles_sub_->latest(now(), obstacles_timeout_, &age)) {
      BarrierBox b;
      b.centre = o.position + o.velocity * age;
      b.half = 0.5 * o.size.cwiseAbs() + Eigen::Vector3d::Constant(std::max(obstacle_margin_, 0.0)) + grow;
      if (!o.floating && b.centre.z() - b.half.z() > 0.0) {
        const double top = b.centre.z() + b.half.z(), bottom = -grow.z();
        b.centre.z() = 0.5 * (top + bottom);
        b.half.z() = 0.5 * (top - bottom);
      }
      b.velocity = o.velocity;
      Eigen::Vector3d n;
      if (boxDistance(position_, b.centre, b.half, &n) <= safety_.range) {boxes.push_back(b);}
    }
  }
  // Nothing moving near, and back on the path: nothing to do.
  if (boxes.empty() && safety_offset_.norm() < 1e-3) {
    safety_offset_.setZero();
    safety_was_active_ = false;
    return v_base;
  }
  // The map's voxels around the vehicle as still boxes (grown by the vehicle's half size
  // only: the planned path keeps planning_margin from them), so that backing away from an
  // object does not run the vehicle into a wall. The nearest ones only.
  if (safety_static_ && map_ && !boxes.empty()) {
    const double res = map_->resolution();
    const Eigen::Vector3d half = Eigen::Vector3d::Constant(0.5 * res) + 0.5 * robot_size_;
    const double reach = 1.0;
    std::vector<std::pair<double, Eigen::Vector3d>> near;
    const Eigen::Vector3d lo = position_ - half - Eigen::Vector3d::Constant(reach);
    const Eigen::Vector3d hi = position_ + half + Eigen::Vector3d::Constant(reach);
    map_->forEachChunk([&](const uav_nav_core::OccupancyChunk & c) {
        if ((c.max.array() < lo.array()).any() || (c.min.array() > hi.array()).any()) {return true;}
        for (const auto & v : c.centres) {
          if ((v.array() < lo.array()).any() || (v.array() > hi.array()).any()) {continue;}
          near.emplace_back(boxDistance(position_, v, half, nullptr), v);
        }
        return true;
      });
    constexpr size_t kMostVoxels = 24;
    if (near.size() > kMostVoxels) {
      std::nth_element(
        near.begin(), near.begin() + kMostVoxels, near.end(),
        [](const auto & a, const auto & b) {return a.first < b.first;});
      near.resize(kMostVoxels);
    }
    for (const auto & [d, v] : near) {
      BarrierBox b;
      b.centre = v;
      b.half = half;
      boxes.push_back(b);
    }
  }
  // Back towards the path at return_rate per metre off it, through the filter too.
  Eigen::Vector3d back = -safety_return_rate_ * safety_offset_;
  if (back.norm() > 0.5) {back *= 0.5 / back.norm();}
  const auto r = filterVelocity(position_, v_base + back, boxes, safety_);
  if (r.active) {
    ++safety_ticks_;
    if (!r.feasible) {++safety_infeasible_ticks_;}
    if (!safety_was_active_) {
      ++safety_episodes_;
      RCLCPP_WARN(
        get_logger(), "Safety filter: moving object %.2f m away, velocity changed by %.2f m/s%s",
        r.least_distance, (r.velocity - v_base - back).norm(), r.feasible ? "" : " (infeasible)");
    }
  }
  safety_was_active_ = r.active;
  safety_offset_ += (r.velocity - v_base) * dt;
  if (safety_offset_.norm() > safety_max_offset_) {
    safety_offset_ *= safety_max_offset_ / safety_offset_.norm();
  }
  if (boxes.empty() && safety_offset_.norm() < 0.02) {safety_offset_.setZero();}
  return r.velocity;
}

void ControllerServer::publishSetpoint(
  const Eigen::Vector3d & pos_in, double yaw_world,
  const std::optional<Eigen::Vector3d> & vel_world,
  const std::optional<Eigen::Vector3d> & acc_world)
{
  // A dodge moves whatever is commanded while airborne (hold point or path reference), and
  // its own speed adds to the velocity sent.
  Eigen::Vector3d pos_world = pos_in;
  std::optional<Eigen::Vector3d> vel = vel_world;
  if (state_ == State::HOVER || state_ == State::FOLLOW_PATH) {
    pos_world += dodge_offset_;
    if (vel) {*vel += dodge_velocity_;}
    if (safety_enabled_) {
      const Eigen::Vector3d v_base = (vel ? *vel : Eigen::Vector3d::Zero()) +
        (vel ? Eigen::Vector3d::Zero() : dodge_velocity_);
      const Eigen::Vector3d v = safetyFilter(v_base, tick_dt_);
      pos_world += safety_offset_;
      if (vel || safety_offset_.norm() > 1e-3) {vel = v;}
    }
  } else {
    safety_offset_.setZero();
  }
  const Eigen::Vector3d ned = worldToNed(pos_world, world_frame_);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  TrajectorySetpoint msg{};
  msg.position = {static_cast<float>(ned.x()), static_cast<float>(ned.y()),
    static_cast<float>(ned.z())};
  msg.velocity = {nan, nan, nan};
  if (vel) {
    // worldToNed only swaps and negates axes, so it maps velocities as well.
    const Eigen::Vector3d v = worldToNed(*vel, world_frame_);
    msg.velocity = {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
  }
  msg.acceleration = {nan, nan, nan};
  if (acc_world) {
    const Eigen::Vector3d acc = worldToNed(*acc_world, world_frame_);
    msg.acceleration = {
      static_cast<float>(acc.x()), static_cast<float>(acc.y()), static_cast<float>(acc.z())};
  }
  msg.jerk = {nan, nan, nan};
  msg.yaw = static_cast<float>(worldYawToNed(yaw_world, world_frame_));
  msg.yawspeed = nan;
  msg.timestamp = px4Timestamp();
  if (px4_mode_) {
    // The mode sends it while PX4 has it selected.
    Px4ExternalMode::Setpoint sp;
    sp.position_ned = ned.cast<float>();
    if (vel_world) {sp.velocity_ned = Eigen::Vector3f(msg.velocity[0], msg.velocity[1], msg.velocity[2]);}
    if (acc_world) {
      sp.acceleration_ned = Eigen::Vector3f(msg.acceleration[0], msg.acceleration[1], msg.acceleration[2]);
    }
    sp.yaw_ned = msg.yaw;
    px4_mode_->setSetpoint(sp);
    return;
  }
  setpoint_pub_->publish(msg);
}

void ControllerServer::publishVehicleCommand(uint32_t command, float p1, float p2, bool unset_rest)
{
  VehicleCommand msg{};
  msg.param1 = p1;
  msg.param2 = p2;
  if (unset_rest) {
    // NaN: "unchanged" (yaw) / "here" (position) for the navigation commands.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    msg.param3 = msg.param4 = nan;
    msg.param5 = msg.param6 = static_cast<double>(nan);
    msg.param7 = nan;
  }
  msg.command = command;
  msg.target_system = static_cast<uint8_t>(target_system_);
  msg.target_component = static_cast<uint8_t>(target_component_);
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  msg.timestamp = px4Timestamp();
  command_pub_->publish(msg);
}

void ControllerServer::land(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ == State::LANDING) {
    res->success = true;
    res->message = "already landing";
    return;
  }
  if (state_ != State::HOVER || goal_) {
    res->success = false;
    res->message = state_ == State::FOLLOW_PATH || goal_ ?
      "following a path: cancel it first" : "not flying in " + modeLabel();
    return;
  }
  // PX4's Land mode: it descends straight down, detects the ground and disarms.
  RCLCPP_INFO(get_logger(), "Landing (PX4's Land mode)");
  land_requested_at_.reset();
  hold_position_ = position_;
  state_ = State::LANDING;
  updateLanding(now());
  publishState(true);
  res->success = true;
  res->message = "landing";
}

void ControllerServer::updateLanding(const rclcpp::Time & t)
{
  if (status_received_ && !isArmed()) {
    RCLCPP_INFO(get_logger(), "Landed: on the ground until a takeoff is asked for");
    land_requested_at_.reset();
    on_ground_hold_ = true;
    hold_position_ = position_;
    hold_yaw_ = yaw_;
    offboard_counter_ = 0;
    state_ = State::PRE_OFFBOARD;
    publishState(true);
    return;
  }
  const bool in_land = nav_state_ == VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
  if (in_land) {return;}
  if (!inControlMode() && land_requested_at_ && (t - *land_requested_at_).seconds() > 1.0) {
    // Neither in Land nor in the controller's mode: the pilot (or a failsafe) took over.
    RCLCPP_WARN(get_logger(), "Landing interrupted: the vehicle left PX4's Land mode");
    land_requested_at_.reset();
    hold_position_ = position_;
    hold_yaw_ = yaw_;
    offboard_counter_ = 0;
    pilot_override_ = isArmed();
    state_ = State::PRE_OFFBOARD;
    publishState(true);
    return;
  }
  const uint32_t cmd = VehicleCommand::VEHICLE_CMD_NAV_LAND;
  if (inControlMode() && commands_.due(cmd, t.seconds())) {
    publishVehicleCommand(cmd, 0.f, 0.f, true);
    commands_.sent(cmd, t.seconds());
    if (!land_requested_at_) {land_requested_at_ = t;}
  }
}

void ControllerServer::takeoff(std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (state_ == State::HOVER || state_ == State::FOLLOW_PATH || state_ == State::TAKEOFF) {
    res->success = true;
    res->message = "already flying";
    return;
  }
  if (state_ != State::PRE_OFFBOARD) {
    res->success = false;
    res->message = state_ == State::LANDING ? "landing" : "no vehicle odometry yet";
    return;
  }
  if (on_ground_hold_) {RCLCPP_INFO(get_logger(), "Takeoff asked for");}
  on_ground_hold_ = false;
  publishState(true);
  res->success = auto_arm_;
  res->message = auto_arm_ ? "taking off" :
    "auto_arm is off: arm and select " + modeLabel() + " from the RC/GCS";
}

void ControllerServer::engageModeAndArm()
{
  // One command at a time, each only when its retry is due: PX4's refusal (with the
  // reason in the log) makes the next try wait longer.
  const double t = now().seconds();
  if (!inControlMode()) {
    if (externalMode()) {
      const uint32_t cmd = VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;
      if (commands_.due(cmd, t)) {
        publishVehicleCommand(cmd, static_cast<float>(*px4_mode_->modeId()));
        commands_.sent(cmd, t);
        RCLCPP_INFO(get_logger(), "Requesting %s", modeLabel().c_str());
      }
    } else {
      const uint32_t cmd = VehicleCommand::VEHICLE_CMD_DO_SET_MODE;
      if (commands_.due(cmd, t)) {
        // param1 = 1 (custom mode), param2 = 6 (PX4_CUSTOM_MAIN_MODE_OFFBOARD)
        publishVehicleCommand(cmd, 1.f, 6.f);
        commands_.sent(cmd, t);
        RCLCPP_INFO(get_logger(), "Requesting OFFBOARD mode");
      }
    }
    return;  // arm once in the mode: PX4 runs the mode's arming checks then
  }
  const uint32_t cmd = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
  if (!isArmed() && commands_.due(cmd, t)) {
    publishVehicleCommand(cmd, 1.f);
    commands_.sent(cmd, t);
    RCLCPP_INFO(get_logger(), "Requesting ARM");
  }
}

}  // namespace uav_controller_server

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(uav_controller_server::ControllerServer)
