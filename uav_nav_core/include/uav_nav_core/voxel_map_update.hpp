// The map as a stream of changes (uav_nav_msgs/VoxelMapUpdate), for subscribers outside the
// navigation container. The map server publishes the voxels that changed with every new
// snapshot and the whole map as a keyframe now and then; VoxelMapAssembler turns that stream
// back into the same VoxelMap the servers get in the container, at a cost bounded by the
// changes (unchanged chunks are shared, as in the map server's own snapshots).
#ifndef UAV_NAV_CORE__VOXEL_MAP_UPDATE_HPP_
#define UAV_NAV_CORE__VOXEL_MAP_UPDATE_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <uav_nav_msgs/msg/voxel_map_update.hpp>

#include "uav_nav_core/occupancy_map.hpp"
#include "uav_nav_core/voxel_map.hpp"

namespace uav_nav_core
{

// Reliable, a few updates deep: a lost update costs the receiver a wait for the next keyframe.
inline rclcpp::QoS voxelMapUpdateQoS() {return rclcpp::QoS(rclcpp::KeepLast(20)).reliable();}

void toCells(const std::vector<Bonxai::CoordT> & coords, std::vector<int32_t> & cells);
// Seen chunks as VoxelMapUpdate.seen_keys / seen_words.
void toSeenChunks(
  const std::vector<ChunkBits> & chunks, std::vector<int32_t> & keys, std::vector<uint64_t> & words);
// Every seen chunk of a snapshot (for a keyframe).
std::vector<ChunkBits> seenChunks(const OccupancySnapshot & snapshot);

class VoxelMapAssembler
{
public:
  // Applies one update and returns the map after it, or null while there is no map yet
  // (before the first keyframe, or after a missed update until the next keyframe).
  std::shared_ptr<const VoxelMap> apply(const uav_nav_msgs::msg::VoxelMapUpdate & msg);
  bool synced() const {return sequence_.has_value();}
  size_t missed() const {return missed_;}  // updates lost so far (gaps in the sequence)

private:
  std::shared_ptr<const OccupancySnapshot> snapshot_;
  std::optional<uint64_t> sequence_;
  double resolution_{0.0};
  size_t missed_{0};
};

// The map for a server, from either source (map_source parameter):
//  - "full": the voxel_map topic, shared without a copy inside the navigation container;
//  - "updates": the update stream, rebuilt with a VoxelMapAssembler (separate processes,
//    remote machines), so the whole map does not cross the network with every scan.
// The callback gets a VoxelMap either way, on the node's executor thread.
class MapSubscription
{
public:
  using Callback = std::function<void(std::shared_ptr<const VoxelMap>)>;
  // Throws std::invalid_argument for an unknown source.
  MapSubscription(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & source,
    const std::string & map_topic, const std::string & updates_topic, Callback callback);
  const std::string & topic() const {return topic_;}

private:
  rclcpp::Subscription<VoxelMap>::SharedPtr full_;
  rclcpp::Subscription<uav_nav_msgs::msg::VoxelMapUpdate>::SharedPtr updates_;
  VoxelMapAssembler assembler_;
  std::string topic_;
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__VOXEL_MAP_UPDATE_HPP_
