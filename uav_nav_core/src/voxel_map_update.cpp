#include "uav_nav_core/voxel_map_update.hpp"

#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace uav_nav_core
{

namespace
{

std::vector<Bonxai::CoordT> fromCells(const std::vector<int32_t> & cells)
{
  std::vector<Bonxai::CoordT> out;
  out.reserve(cells.size() / 3);
  for (size_t i = 0; i + 2 < cells.size(); i += 3) {out.push_back({cells[i], cells[i + 1], cells[i + 2]});}
  return out;
}

}  // namespace

void toCells(const std::vector<Bonxai::CoordT> & coords, std::vector<int32_t> & cells)
{
  cells.clear();
  cells.reserve(3 * coords.size());
  for (const auto & c : coords) {
    cells.push_back(c.x);
    cells.push_back(c.y);
    cells.push_back(c.z);
  }
}

std::shared_ptr<const VoxelMap> VoxelMapAssembler::apply(const uav_nav_msgs::msg::VoxelMapUpdate & msg)
{
  if (!(msg.resolution > 0.0)) {return nullptr;}
  if (msg.keyframe) {
    snapshot_ = std::make_shared<const OccupancySnapshot>(msg.resolution, fromCells(msg.added));
    resolution_ = msg.resolution;
    sequence_ = msg.sequence;
  } else {
    if (!sequence_) {return nullptr;}             // waiting for a keyframe
    if (msg.sequence <= *sequence_) {return nullptr;}  // old or repeated
    if (msg.sequence != *sequence_ + 1 || msg.resolution != resolution_) {
      missed_ += msg.sequence - *sequence_ - 1;
      sequence_.reset();                          // the map is no longer known exactly
      return nullptr;
    }
    // Start every touched chunk from what the snapshot has, apply the changes.
    std::unordered_map<Bonxai::CoordT, ChunkBits, CoordHash> chunks;
    const auto touch = [&](const Bonxai::CoordT & c) -> ChunkBits & {
        const Bonxai::CoordT key = ChunkBits::keyOf(c);
        auto [it, inserted] = chunks.try_emplace(key);
        if (inserted) {
          const OccupancyChunk * old = snapshot_->chunk(key);
          if (old) {it->second = old->bits;} else {it->second.key = key;}
        }
        return it->second;
      };
    for (const auto & c : fromCells(msg.removed)) {touch(c).set(c, false);}
    for (const auto & c : fromCells(msg.added)) {touch(c).set(c, true);}
    std::vector<ChunkBits> changed;
    changed.reserve(chunks.size());
    for (auto & [key, bits] : chunks) {changed.push_back(bits);}
    if (!changed.empty()) {snapshot_ = snapshot_->withChunks(changed);}
    sequence_ = msg.sequence;
  }
  auto map = std::make_shared<VoxelMap>();
  map->header = msg.header;
  map->snapshot = snapshot_;
  return map;
}

MapSubscription::MapSubscription(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & source,
  const std::string & map_topic, const std::string & updates_topic, Callback callback)
{
  if (source == "full") {
    topic_ = map_topic;
    full_ = node.create_subscription<VoxelMap>(
      map_topic, voxelMapQoS(),
      [cb = std::move(callback)](std::shared_ptr<const VoxelMap> m) {cb(std::move(m));});
  } else if (source == "updates") {
    topic_ = updates_topic;
    updates_ = node.create_subscription<uav_nav_msgs::msg::VoxelMapUpdate>(
      updates_topic, voxelMapUpdateQoS(),
      [this, cb = std::move(callback)](const uav_nav_msgs::msg::VoxelMapUpdate & m) {
        if (auto map = assembler_.apply(m)) {cb(std::move(map));}
      });
  } else {
    throw std::invalid_argument("map_source must be \"full\" or \"updates\", not \"" + source + "\"");
  }
}

}  // namespace uav_nav_core
