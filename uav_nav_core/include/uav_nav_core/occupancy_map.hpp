// Probabilistic 3D occupancy map built from lidar scans on a Bonxai voxel grid, and the
// immutable snapshots of its occupied voxels that the planner and controller check
// collisions against.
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
#include <vector>

#include <Eigen/Core>

#include "bonxai/bonxai.hpp"

namespace uav_nav_core
{

struct MapOptions
{
  double resolution{0.2};  // voxel edge [m]
  double max_range{15.0};  // [m] longer rays only clear free space up to this distance
  double min_z{0.3};       // [m] points outside [min_z, max_z] in the map frame are dropped
  double max_z{6.0};
  double prob_hit{0.7};
  double prob_miss{0.4};
  double clamp_min{0.12};
  double clamp_max{0.97};
  bool exact_rays{true};   // exact voxel traversal (false: faster Bresenham approximation)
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

// Occupied voxels of the map at one instant. Read-only, so the planner thread can use it
// while the map keeps being updated, and cheap to share between nodes in one process.
class OccupancySnapshot
{
public:
  explicit OccupancySnapshot(double resolution);
  // From a list of occupied cells (the ROS message, tests).
  OccupancySnapshot(double resolution, const std::vector<Bonxai::CoordT> & occupied);

  double resolution() const {return resolution_;}
  size_t size() const {return count_;}
  size_t chunkCount() const {return chunk_count_;}
  // All occupied cells, collected on demand (O(size)).
  std::vector<Bonxai::CoordT> voxels() const;
  bool isOccupied(const Bonxai::CoordT & c) const;
  // True if any voxel with lo <= coord <= hi (inclusive, per axis) is occupied.
  bool anyOccupied(const Bonxai::CoordT & lo, const Bonxai::CoordT & hi) const;
  // The chunk with this key (ChunkBits::keyOf), or null if none of its voxels is occupied.
  const OccupancyChunk * chunk(const Bonxai::CoordT & key) const;

  // Calls f(const OccupancyChunk &) for every non-empty chunk; f returns false to stop.
  template<typename F>
  void forEachChunk(F && f) const
  {
    for (const auto & [key, region] : regions_) {
      for (const auto & c : region->slots) {
        if (c && !f(*c)) {return;}
      }
    }
  }

  // A copy of this snapshot with the given chunks replaced (an empty one removes the chunk).
  // Every other chunk is shared with this snapshot, not copied.
  std::shared_ptr<const OccupancySnapshot> withChunks(const std::vector<ChunkBits> & changed) const;

private:
  // Chunks are grouped by 8^3 into regions (64^3 voxels), each a table of chunk pointers:
  // a new snapshot copies the small region map and only the tables of the regions it changes.
  struct Region
  {
    std::array<std::shared_ptr<const OccupancyChunk>, 512> slots;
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
  void replace(const std::vector<ChunkBits> & changed);

  double resolution_;
  size_t count_{0}, chunk_count_{0};
  std::unordered_map<Bonxai::CoordT, std::shared_ptr<const Region>, CoordHash> regions_;
};

// What changed between two snapshots.
struct MapDelta
{
  std::vector<Bonxai::CoordT> added, removed;
  void clear() {added.clear(); removed.clear();}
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
  // non-finite points and points outside [min_z, max_z] are skipped. Returns the points
  // inserted.
  size_t insert(const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & origin);
  void reset();

  // The occupied voxels now. Rebuilds only the chunks whose voxels changed state since the
  // previous call (the same snapshot if none did); `delta`, if given, gets those changes.
  std::shared_ptr<const OccupancySnapshot> snapshot(MapDelta * delta = nullptr);
  size_t memoryUsage() const;  // [bytes]
  const MapOptions & options() const {return options_;}

  // The whole probabilistic map (free space included) as a Bonxai serialized grid. load()
  // throws std::runtime_error if the file cannot be read or its resolution differs.
  void save(const std::string & filename) const;
  void load(const std::string & filename);

private:
  using Grid = Bonxai::VoxelGrid<MapCell>;
  bool occupied(const MapCell & c) const {return c.probability_log > threshold_;}
  // Chunk bits of the occupied voxels of the grid leaf with this chunk key.
  ChunkBits readChunk(const Bonxai::CoordT & key) const;
  void markAllChunks();

  MapOptions options_;
  int32_t hit_, miss_, clamp_min_, clamp_max_, threshold_;
  std::unique_ptr<Grid> grid_;
  std::vector<Eigen::Vector3d> filtered_;
  std::vector<std::pair<Bonxai::CoordT, MapCell *>> ray_targets_;
  std::vector<MapCell *> traversed_;
  // Chunks with a voxel that changed state since the last snapshot.
  std::unordered_set<Bonxai::CoordT, CoordHash> dirty_;
  std::shared_ptr<const OccupancySnapshot> snapshot_;
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__OCCUPANCY_MAP_HPP_
