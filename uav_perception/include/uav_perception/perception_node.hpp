// Perception node: finds the moving objects in each lidar scan (ObstacleTracker) and splits
// the scan in two:
//  - topics.static_cloud: the scan without the points of moving objects, same frame and
//    stamp. The map server maps this instead of the raw scan, so people and vehicles passing
//    by do not end up in the map as walls;
//  - topics.obstacles: the moving objects (uav_nav_msgs/DynamicObstacleArray, map frame), for
//    the planner and controller (collision boxes swept along their velocity), the behavior
//    server (wait until they pass) and the map server (clears where they were). An object out
//    of view or seen only in part is published as a box from where it was last fully seen to
//    where its velocity predicts it, grown by coast_growth * speed * the time since (it may
//    have stopped or turned). Vertical speeds under vertical_deadband go out as 0 (a few
//    lidar rows across an object make them up as the drone climbs past it).
// Its "seen free" test uses the map server's map (map_source, as for the other servers).
// topics.extra_clouds (the front depth camera's cloud) have a tracker of their own
// (camera_tracking.*, on every stride-th pixel of each row and column): the camera sees what
// is close in front and below the lidar's view (a person walking up under the drone), which
// the lidar tracks only predict. Its moving objects go out with the lidar's, unless a lidar
// track already covers them. Points of either sensor inside a moving object's box (of either
// tracker, where it is predicted) are removed; the rest of the extra clouds go out on
// topics.static_cloud too, in their own frame, so the map server maps both sensors.
#ifndef UAV_PERCEPTION__PERCEPTION_NODE_HPP_
#define UAV_PERCEPTION__PERCEPTION_NODE_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <message_filters/subscriber.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "uav_nav_core/tf_buffer.hpp"
#include "uav_nav_core/voxel_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"
#include "uav_nav_msgs/msg/dynamic_obstacle_array.hpp"
#include "uav_perception/obstacle_tracker.hpp"

namespace uav_perception
{

class PerceptionNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using CloudFilter =
    tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2, uav_nav_core::TfBuffer>;

  explicit PerceptionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PerceptionNode() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void extraCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  // points_ / index_ from the scan (map frame); false if its tf is unknown.
  bool loadScan(
    const sensor_msgs::msg::PointCloud2 & msg, Eigen::Matrix3d & rot, Eigen::Vector3d & origin);
  // The scan without the points flagged in `dynamic` (one flag per points_ entry) on
  // static_cloud; returns how many were removed.
  size_t publishStatic(const sensor_msgs::msg::PointCloud2 & msg, const std::vector<uint8_t> & dynamic);
  void publishMarkers(const std_msgs::msg::Header & header);
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // parameters
  std::string map_frame_, cloud_topic_, static_topic_, obstacles_topic_;
  std::string map_topic_, map_updates_topic_, map_source_;
  double min_z_{0.3}, max_z_{6.0}, max_range_{30.0};
  std::vector<std::string> extra_cloud_topics_;
  double extra_margin_{0.2};  // [m] around moving objects' boxes in the extra clouds
  bool markers_{true};
  TrackerOptions tracker_options_;
  double max_turn_rate_{0.6}, max_vertical_speed_{0.8};  // steady.*: above, scans do not vote
  double coast_growth_{0.5};  // a predicted (not seen) object's box grows by this * speed * time
  double vertical_deadband_{0.5};  // [m/s] vertical speeds published as 0 below this

  // The scan callbacks come through tf2 MessageFilters, which call them from whichever thread
  // makes the scan transformable: the executor's, or the tf listener's own when the tf
  // arrives after the scan. So the lidar and the depth camera callbacks can run at once,
  // and both refill points_ / index_. This lock serializes them, and guards what they share
  // with the map callback, the diagnostics and the lifecycle (tracker_, map_, the counters).
  std::mutex scan_mutex_;
  std::unique_ptr<ObstacleTracker> tracker_;
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> map_;
  std::vector<Eigen::Vector3d> points_;  // usable points of the scan, map frame
  std::vector<size_t> index_;            // their index in the scan
  struct SensorPose
  {
    std::optional<double> time;
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
  };
  // Steady (not turning or climbing fast, steady.*) since the sensor's last scan; updates pose.
  bool steadySince(SensorPose & pose, double t, const Eigen::Matrix3d & rot, const Eigen::Vector3d & origin) const;
  // The camera tracker's moving objects (camera_tracking.*); null when off.
  std::unique_ptr<ObstacleTracker> camera_tracker_;
  SensorPose lidar_pose_, camera_pose_;
  int camera_stride_{4};
  double camera_duplicate_margin_{0.3};  // [m] a camera track this close to a lidar one is it
  static constexpr uint32_t kCameraIdOffset = 1u << 20;

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_pub_;
  rclcpp_lifecycle::LifecyclePublisher<uav_nav_msgs::msg::DynamicObstacleArray>::SharedPtr obstacles_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::unique_ptr<uav_nav_core::MapSubscription> map_sub_;
  std::shared_ptr<uav_nav_core::TfBuffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> cloud_sub_;
  std::shared_ptr<CloudFilter> cloud_filter_;
  struct CloudInput
  {
    std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> sub;
    std::shared_ptr<CloudFilter> filter;
  };
  std::vector<CloudInput> extra_clouds_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  bool active_{false};
  size_t last_marker_count_{0};
  // diagnostics
  size_t scans_{0}, diag_scans_{0}, removed_points_{0}, diag_points_{0}, unsteady_scans_{0};
  double diag_ms_{0.0};
  size_t extra_scans_{0}, diag_extra_scans_{0}, extra_removed_{0};
  size_t camera_published_{0};  // camera-only moving-object messages
  double diag_extra_ms_{0.0};
  std::optional<rclcpp::Time> last_scan_time_;
};

}  // namespace uav_perception

#endif  // UAV_PERCEPTION__PERCEPTION_NODE_HPP_
