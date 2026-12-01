// Map server: builds the 3D occupancy map (Bonxai) from the lidar and publishes a snapshot of
// its occupied voxels after every scan as uav_nav_core::VoxelMap. Loaded in the same
// component container as the planner and controller servers (intra-process comms on), they
// receive the published snapshot itself: the map is never copied or serialized.
//
// The map stays bounded on long flights: blocks farther than forget.radius from the vehicle
// are dropped every forget.period. Moving objects reported by the perception node
// (dynamic_obstacles.topic) are cleared from the map where they are and where they just were,
// so they leave no trail of occupied voxels behind them.
#ifndef UAV_MAP_SERVER__MAP_SERVER_HPP_
#define UAV_MAP_SERVER__MAP_SERVER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <message_filters/subscriber.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_ros/buffer.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "uav_map_server/no_return.hpp"
#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/tf_buffer.hpp"
#include "uav_nav_msgs/msg/dynamic_obstacle_array.hpp"
#include "uav_nav_core/voxel_map.hpp"
#include "uav_nav_core/voxel_map_update.hpp"
#include "uav_nav_msgs/srv/load_map.hpp"
#include "uav_nav_msgs/srv/save_map.hpp"

namespace uav_map_server
{

class MapServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using CloudFilter =
    tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2, uav_nav_core::TfBuffer>;

  explicit MapServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MapServer() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  // lidar: the cloud of topics.cloud, whose rays without a return clear space (no_return.*).
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg, bool lidar);
  // New snapshot of the map. When it changed (or `force`): voxel_map topic; when it changed:
  // the changes on the updates topic; the RViz markers, throttled.
  void publishMap(const rclcpp::Time & stamp, bool force = false);
  // The last changes (or the whole map, for a keyframe) on the updates topic, if anyone listens.
  void publishUpdate(const rclcpp::Time & stamp, bool keyframe);
  void saveMap(
    const std::shared_ptr<uav_nav_msgs::srv::SaveMap::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::SaveMap::Response> res);
  void loadMap(
    const std::shared_ptr<uav_nav_msgs::srv::LoadMap::Request> req,
    std::shared_ptr<uav_nav_msgs::srv::LoadMap::Response> res);
  void publishMarkers(const uav_nav_core::OccupancySnapshot & snap, const rclcpp::Time & stamp);
  void resetMap();
  // Drops what lies beyond forget.radius from the last scan origin.
  void forgetFar();
  // Clears each moving object's box and trail from the map (next snapshot).
  void obstaclesCallback(const uav_nav_msgs::msg::DynamicObstacleArray & msg);
  // /diagnostics: scan rate and age, dropped scans, map size, insert and publish times.
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // parameters
  std::string map_frame_, cloud_topic_, map_topic_, updates_topic_;
  std::vector<std::string> extra_cloud_topics_;
  std::string map_file_;          // loaded at configure, restored by reset_map
  double keyframe_period_{5.0};   // [s] whole map on the updates topic
  uav_nav_core::MapOptions map_options_;
  double marker_period_{0.5};    // [s] (0 = no markers)
  double republish_period_{1.0}; // [s] republish the last snapshot when no scan arrives
  double marker_max_z_{5.0};     // [m] top of the marker colour scale
  double scan_timeout_{1.0};     // [s] diagnostics: WARN when no scan was inserted for this long
  bool updates_seen_{true};      // the updates carry the seen layer
  double forget_radius_{0.0};    // [m] (0 = keep everything)
  double forget_period_{2.0};    // [s]
  std::string obstacles_topic_;  // empty: no clearing of moving objects
  double clear_margin_{0.1};     // [m] around each object's box

  // The cloud callbacks come through tf2 MessageFilters, which call them from whichever
  // thread makes a scan transformable: the executor's or the tf listener's own. This lock
  // keeps them from inserting into the map at the same time as each other, or as the
  // executor's moving-object clearing, forgetting, publishing, services and diagnostics.
  // Recursive: some of those call one another (a reset publishes the map).
  std::recursive_mutex map_mutex_;
  std::unique_ptr<uav_nav_core::OccupancyMap> map_;
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> last_snapshot_;
  std::vector<Eigen::Vector3d> cloud_points_, free_ends_;
  double no_return_range_{0.0}, no_return_max_error_{0.035};
  LidarGeometry lidar_geometry_;
  std::optional<Eigen::Vector3d> last_origin_;  // sensor position of the last scan

  rclcpp::Publisher<uav_nav_core::VoxelMap>::SharedPtr map_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp_lifecycle::LifecyclePublisher<uav_nav_msgs::msg::VoxelMapUpdate>::SharedPtr updates_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
  rclcpp::Service<uav_nav_msgs::srv::SaveMap>::SharedPtr save_srv_;
  rclcpp::Service<uav_nav_msgs::srv::LoadMap>::SharedPtr load_srv_;
  rclcpp::TimerBase::SharedPtr republish_timer_, keyframe_timer_, forget_timer_;
  rclcpp::Subscription<uav_nav_msgs::msg::DynamicObstacleArray>::SharedPtr obstacles_sub_;
  std::shared_ptr<uav_nav_core::TfBuffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  // topics.cloud and topics.extra_clouds, each held back until its tf is known.
  struct CloudInput
  {
    std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>> sub;
    std::shared_ptr<CloudFilter> filter;
  };
  std::vector<CloudInput> clouds_;
  std::unique_ptr<diagnostic_updater::Updater> diagnostics_;

  bool active_{false};
  std::optional<rclcpp::Time> last_marker_publish_;
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> last_marker_snapshot_;
  size_t last_marker_subs_{0};
  uav_nav_core::MapDelta delta_;    // changes of the last snapshot
  uint64_t update_sequence_{0};
  size_t last_update_subs_{0};
  bool keyframe_pending_{false};    // the map was reset or loaded: the next update is whole
  bool published_since_tick_{false};
  double insert_ms_sum_{0.0}, snapshot_ms_sum_{0.0};
  size_t scans_since_log_{0}, scans_total_{0};
  // Diagnostics, since the last /diagnostics update: scans received / inserted, time spent.
  size_t diag_received_{0}, diag_inserted_{0};
  size_t diag_no_return_rays_{0}, diag_no_return_rejected_{0};
  double diag_insert_ms_{0.0}, diag_publish_ms_{0.0};
  size_t forgotten_total_{0}, cleared_total_{0}, obstacle_msgs_{0};
  std::optional<rclcpp::Time> last_scan_time_, last_diag_time_;
};

}  // namespace uav_map_server

#endif  // UAV_MAP_SERVER__MAP_SERVER_HPP_
