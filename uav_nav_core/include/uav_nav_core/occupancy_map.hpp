// Probabilistic 3D occupancy map built from lidar scans on a Bonxai voxel grid, and the
// immutable snapshots of its occupied voxels that the planner and controller check
// collisions against. Snapshots also carry the voxels the lidar has seen at all (a voxel
// exists in the grid once a ray reached it), so a behaviour can keep to known space.
//
// Snapshots are incremental. The occupied voxels are kept in chunks of 8^3 voxels (aligned
// like Bonxai's leaves), and a new snapshot shares every chunk that did not change with the
// previous one: building it costs the chunks the last scans changed, not the size of the map.
// A scan that changes no voxel's occupied / free state gives back the same snapshot.
#ifndef UAV_NAV_CORE__OCCUPANCY_MAP_HPP_
#define UAV_NAV_CORE__OCCUPANCY_MAP_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "bonxai/bonxai.hpp"

namespace uav_nav_core
{

struct MapOptions
{
  double resolution{0.2};  // voxel edge [m]
  double max_range{15.0};  // [m] longer rays only clear free space up to this distance
  double min_z{0.3};       // [m] points outside [min_z, max_z] in the map frame are not mapped
  double max_z{6.0};
  // Rays to points outside [min_z, max_z] (the ground, mostly) still clear the free space up
  // to where they leave the band: what the lidar looks through towards the ground is known to
  // be free. Without it, space below the vehicle is only cleared by rays that end inside the
  // band, and whatever was mapped there (a person who walked away) stays.
  bool clear_to_band{true};
  double prob_hit{0.7};
  double prob_miss{0.4};
  double clamp_min{0.12};
  double clamp_max{0.97};
  bool exact_rays{true};   // exact voxel traversal (false: faster Bresenham approximation)
  // [m] An obstacle that appears in space seen free before (a sliding door closing, something
  // moved in) is often seen only in part at close range: the lidar sees its top, not the
  // space below it, which keeps its old "free" state. When a voxel seen free turns occupied,
  // the free voxels below it, down to this depth, that this scan did not see through are made
  // unseen again; the collision check then treats the space under the obstacle as blocked
  // (unseen space under an obstacle) until the sensors see through it. 0: off.
  // Only for something new up close: a voxel within unsee_max_range of the sensor
  // (horizontally) with no occupied horizontal neighbour before the scan (not the flicker of
  // an existing surface, a wall face seen at a grazing angle). The column stops at a voxel
  // beside an occupied one: an existing surface bounds the space there.
  double unsee_below_new{2.0};
  double unsee_max_range{5.0};  // [m]
};

struct CoordHash
{
  size_t operator()(const Bonxai::CoordT & c) const
  {
    return (static_cast<size_t>(static_cast<uint32_t>(c.x)) * 73856093u) ^
           (static_cast<size_t>(static_cast<uint32_t>(c.y)) * 19349663u) ^
           (static_cast<size_t>(static_cast<uint32_t>(c.z)) * 83492791u);
  }
};

// Occupied voxels of one cube of 8^3 voxels: voxel (x, y, z) with x >> 3 == key.x, ... Bit
// (x & 7) + 8 (y & 7) of word (z & 7) is set when the voxel is occupied.
struct ChunkBits
{
  static constexpr int kBits = 3;
  static constexpr int kSize = 1 << kBits;
  Bonxai::CoordT key{0, 0, 0};
  std::array<uint64_t, kSize> words{};

  static Bonxai::CoordT keyOf(const Bonxai::CoordT & c)
  {
    // >> on negative ints is an arithmetic (floor) shift since C++20
    return {c.x >> kBits, c.y >> kBits, c.z >> kBits};
  }
  static uint64_t bit(const Bonxai::CoordT & c)
  {
    return uint64_t{1} << ((c.x & (kSize - 1)) + kSize * (c.y & (kSize - 1)));
  }
  bool test(const Bonxai::CoordT & c) const {return words[c.z & (kSize - 1)] & bit(c);}
  void set(const Bonxai::CoordT & c, bool on)
  {
    auto & w = words[c.z & (kSize - 1)];
    w = on ? (w | bit(c)) : (w & ~bit(c));
  }
  bool empty() const;
};

// A chunk as it sits in a snapshot: the bits plus what the distance queries need.
struct OccupancyChunk
{
  OccupancyChunk(const ChunkBits & bits, double resolution);

  ChunkBits bits;
  uint32_t count{0};
  Eigen::Vector3d min, max;              // bounds of the cube (voxel faces)
  std::vector<Eigen::Vector3d> centres;  // of the occupied voxels
};

// Chunks of one kind keyed by chunk key, grouped by 8^3 into regions (64^3 voxels), each a
// table of chunk pointers: a copy of the layer copies the small region map, and a change
// copies only the tables of the regions it touches. Chunks themselves are never copied.
template<typename ChunkT>
class ChunkLayer
{
public:
  struct Region
  {
    std::array<std::shared_ptr<const ChunkT>, 512> slots;
    uint32_t chunks{0};
  };

  static Bonxai::CoordT regionKeyOf(const Bonxai::CoordT & chunk_key)
  {
    return ChunkBits::keyOf(chunk_key);
  }
  static size_t slotOf(const Bonxai::CoordT & chunk_key)
  {
    return (chunk_key.x & 7) | ((chunk_key.y & 7) << 3) | ((chunk_key.z & 7) << 6);
  }

  size_t chunkCount() const {return chunk_count_;}
  const Region * region(const Bonxai::CoordT & region_key) const
  {
    const auto it = regions_.find(region_key);
    return it == regions_.end() ? nullptr : it->second.get();
  }
  const ChunkT * get(const Bonxai::CoordT & key) const
  {
    const Region * r = region(regionKeyOf(key));
    return r ? r->slots[slotOf(key)].get() : nullptr;
  }
  // Calls f(const ChunkT &) for every chunk; f returns false to stop.
  template<typename F>
  void forEach(F && f) const
  {
    for (const auto & [key, region] : regions_) {
      for (const auto & c : region->slots) {
        if (c && !f(*c)) {return;}
      }
    }
  }
  // Puts make(bits) in the slot of each changed chunk (null removes it). on_remove / on_add
  // see the chunks that leave and enter the layer.
  template<typename Make, typename OnRemove, typename OnAdd>
  void replace(
    const std::vector<ChunkBits> & changed, Make && make, OnRemove && on_remove, OnAdd && on_add)
  {
    // Regions copied by this call (copy on write: the old ones may be shared).
    std::unordered_map<Bonxai::CoordT, std::shared_ptr<Region>, CoordHash> copied;
    for (const auto & bits : changed) {
      const Bonxai::CoordT rk = regionKeyOf(bits.key);
      auto it = copied.find(rk);
      if (it == copied.end()) {
        const auto old = regions_.find(rk);
        it = copied.emplace(
          rk, old == regions_.end() ? std::make_shared<Region>() :
          std::make_shared<Region>(*old->second)).first;
      }
      Region & region = *it->second;
      auto & slot = region.slots[slotOf(bits.key)];
      if (slot) {
        on_remove(*slot);
        --chunk_count_;
        --region.chunks;
      }
      slot = make(bits);
      if (slot) {
        on_add(*slot);
        ++chunk_count_;
        ++region.chunks;
      }
    }
    for (auto & [rk, region] : copied) {
      if (region->chunks == 0) {
        regions_.erase(rk);
      } else {
        regions_[rk] = std::move(region);
      }
    }
  }

private:
  std::unordered_map<Bonxai::CoordT, std::shared_ptr<const Region>, CoordHash> regions_;
  size_t chunk_count_{0};
};

// Occupied voxels of the map at one instant, and the voxels the lidar has seen (free or
// occupied). Read-only, so the planner thread can use it while the map keeps being updated,
// and cheap to share between nodes in one process.
class OccupancySnapshot
{
public:
  // tracks_seen: the snapshot carries the seen layer (snapshots of an OccupancyMap, maps
  // rebuilt from a change stream that has it). Otherwise allSeen() is always false.
  explicit OccupancySnapshot(double resolution, bool tracks_seen = false);
  // From a list of occupied cells (the ROS message, tests); no seen layer.
  OccupancySnapshot(double resolution, const std::vector<Bonxai::CoordT> & occupied);

  double resolution() const {return resolution_;}
  size_t size() const {return count_;}
  size_t chunkCount() const {return occupied_.chunkCount();}
  // All occupied cells, collected on demand (O(size)).
  std::vector<Bonxai::CoordT> voxels() const;
  bool isOccupied(const Bonxai::CoordT & c) const;
  // True if any voxel with lo <= coord <= hi (inclusive, per axis) is occupied.
  bool anyOccupied(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const;
  // The chunk with this key (ChunkBits::keyOf), or null if none of its voxels is occupied.
  const OccupancyChunk * chunk(const Bonxai::CoordT & key) const {return occupied_.get(key);}

  // ---- seen space ----
  bool tracksSeen() const {return tracks_seen_;}
  size_t seenChunkCount() const {return seen_.chunkCount();}
  bool isSeen(const Bonxai::CoordT & c) const;
  // True if every voxel with lo <= coord <= hi has been seen (false without a seen layer).
  bool allSeen(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const;
  // How many voxels with lo <= coord <= hi have been seen (0 without a seen layer).
  size_t countSeen(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const;
  // The seen bits of the chunk with this key, or null if none of its voxels was seen.
  const ChunkBits * seenChunk(const Bonxai::CoordT & key) const {return seen_.get(key);}
  template<typename F>
  void forEachSeenChunk(F && f) const {seen_.forEach(std::forward<F>(f));}

  // Calls f(const OccupancyChunk &) for every non-empty chunk; f returns false to stop.
  template<typename F>
  void forEachChunk(F && f) const {occupied_.forEach(std::forward<F>(f));}

  // A copy of this snapshot with the given chunks replaced (an empty one removes the chunk),
  // occupied and seen. Every other chunk is shared with this snapshot, not copied.
  std::shared_ptr<const OccupancySnapshot> withChunks(
    const std::vector<ChunkBits> & changed, const std::vector<ChunkBits> & seen_changed = {}) const;

private:
  void replace(const std::vector<ChunkBits> & changed, const std::vector<ChunkBits> & seen_changed);

  double resolution_;
  bool tracks_seen_{false};
  size_t count_{0};
  ChunkLayer<OccupancyChunk> occupied_;
  ChunkLayer<ChunkBits> seen_;
};

// What changed between two snapshots.
struct MapDelta
{
  std::vector<Bonxai::CoordT> added, removed;
  std::vector<ChunkBits> seen;  // seen chunks that changed, as they are now (empty: forgotten)
  void clear() {added.clear(); removed.clear(); seen.clear();}
};

// One voxel of the probabilistic map (the layout of Bonxai's ProbabilisticMap cells).
struct MapCell
{
  // transient per-scan state of `flags`; always kUnseen outside insert()
  enum : int32_t { kUnseen = 0, kFree = 1, kHit = 2 };
  int32_t flags : 4;
  int32_t probability_log : 28;  // log-odds of being occupied, fixed point (1e-6)
  MapCell();
};

class OccupancyMap
{
public:
  explicit OccupancyMap(const MapOptions & options);
  ~OccupancyMap();

  // Ray-cast one scan into the map, the way Bonxai's ProbabilisticMap does (one update per
  // touched voxel and scan, a hit wins over a miss). Points and origin are in the map frame;
  // non-finite points are skipped, points outside [min_z, max_z] only clear the ray up to the
  // band (clear_to_band). Returns the points mapped (within the band).
  //
  // free_ends: ends of rays that returned nothing (a lidar ray with nothing within its range).
  // The ray up to the end and the end itself are cleared and marked seen, as for a point past
  // max_range; nothing is hit. A hit of this scan in the same voxel wins.
  size_t insert(
    const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & origin,
    const std::vector<Eigen::Vector3d> & free_ends = {});
  void reset();

  // Forgets everything (occupied, free, seen) in the blocks of 32^3 voxels that lie entirely
  // farther than `radius` from `centre` horizontally, so the map's memory and the cost of
  // whole-map queries stay bounded on a long flight. Returns the voxels forgotten.
  size_t forget(const Eigen::Vector3d & centre, double radius);
  // Forgets the occupied voxels inside the box (map frame), as if never seen: a moving object
  // that was mapped before it was recognised as moving. They do not become free (or seen):
  // the next lidar hit maps a voxel occupied again. Returns the voxels cleared.
  size_t clearBox(const Eigen::Vector3d & min, const Eigen::Vector3d & max);

  // The occupied voxels now. Rebuilds only the chunks whose voxels changed state since the
  // previous call (the same snapshot if none did); `delta`, if given, gets those changes.
  std::shared_ptr<const OccupancySnapshot> snapshot(MapDelta * delta = nullptr);
  size_t memoryUsage() const;  // [bytes]
  // Voxels made unseen under newly appeared obstacles (unsee_below_new), in all.
  size_t unseenBelowNew() const {return unseen_below_new_;}
  const MapOptions & options() const {return options_;}

  // The whole probabilistic map (free space included) as a Bonxai serialized grid. load()
  // throws std::runtime_error if the file cannot be read or its resolution differs.
  void save(const std::string & filename) const;
  void load(const std::string & filename);

private:
  using Grid = Bonxai::VoxelGrid<MapCell>;
  bool occupied(const MapCell & c) const {return c.probability_log > threshold_;}
  // Chunk bits of the occupied / existing (seen) voxels of the grid leaf with this chunk key.
  ChunkBits readChunk(const Bonxai::CoordT & key) const;
  ChunkBits readSeenChunk(const Bonxai::CoordT & key) const;
  void markAllChunks();

  MapOptions options_;
  int32_t hit_, miss_, clamp_min_, clamp_max_, threshold_;
  std::unique_ptr<Grid> grid_;
  std::vector<Eigen::Vector3d> filtered_, clipped_;
  struct RayTarget
  {
    Bonxai::CoordT coord;
    MapCell * cell;
    bool existed;  // the voxel had been seen before this scan
  };
  std::vector<RayTarget> ray_targets_;
  std::vector<Bonxai::CoordT> appeared_;  // seen free before, occupied after this scan
  std::vector<MapCell *> traversed_;
  // Chunks with a voxel that changed state since the last snapshot / that were first seen
  // or forgotten.
  std::unordered_set<Bonxai::CoordT, CoordHash> dirty_, seen_dirty_;
  std::shared_ptr<const OccupancySnapshot> snapshot_;
  size_t unseen_below_new_{0};
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__OCCUPANCY_MAP_HPP_
