#include "uav_nav_core/voxel_map_update.hpp"

#include <algorithm>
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

std::vector<ChunkBits> fromSeenChunks(
  const std::vector<int32_t> & keys, const std::vector<uint64_t> & words)
{
  std::vector<ChunkBits> out;
  const size_t n = std::min(keys.size() / 3, words.size() / ChunkBits::kSize);
  out.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    ChunkBits b;
    b.key = {keys[3 * i], keys[3 * i + 1], keys[3 * i + 2]};
    for (int w = 0; w < ChunkBits::kSize; ++w) {b.words[w] = words[ChunkBits::kSize * i + w];}
    out.push_back(b);
  }
  return out;
}

}  // namespace

void toSeenChunks(
  const std::vector<ChunkBits> & chunks, std::vector<int32_t> & keys, std::vector<uint64_t> & words)
{
  keys.clear();
  words.clear();
  keys.reserve(3 * chunks.size());
  words.reserve(ChunkBits::kSize * chunks.size());
  for (const auto & c : chunks) {
    keys.insert(keys.end(), {c.key.x, c.key.y, c.key.z});
    words.insert(words.end(), c.words.begin(), c.words.end());
  }
}

std::vector<ChunkBits> seenChunks(const OccupancySnapshot & snapshot)
{
  std::vector<ChunkBits> out;
  out.reserve(snapshot.seenChunkCount());
  snapshot.forEachSeenChunk([&out](const ChunkBits & b) {out.push_back(b); return true;});
  return out;
}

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
    const auto seen = fromSeenChunks(msg.seen_keys, msg.seen_words);
    if (!seen.empty()) {snapshot_ = snapshot_->withChunks({}, seen);}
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
    const auto seen = fromSeenChunks(msg.seen_keys, msg.seen_words);
    if (!changed.empty() || !seen.empty()) {snapshot_ = snapshot_->withChunks(changed, seen);}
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
