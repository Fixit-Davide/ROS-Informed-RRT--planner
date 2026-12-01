#include "uav_nav_core/occupancy_map.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <utility>

#include "bonxai/serialization.hpp"
#include "bonxai_map/probabilistic_map.hpp"  // ray iterators and log-odds helpers

namespace uav_nav_core
{

using Bonxai::CoordT;

namespace
{

// Visits the coordinates of the set bits of a chunk.
template<typename F>
void forEachBit(const ChunkBits & b, F && f)
{
  const int n = ChunkBits::kSize;
  for (int z = 0; z < n; ++z) {
    uint64_t w = b.words[z];
    while (w) {
      const int i = std::countr_zero(w);
      w &= w - 1;
      f(CoordT{b.key.x * n + (i & (n - 1)), b.key.y * n + (i >> ChunkBits::kBits), b.key.z * n + z});
    }
  }
}

}  // namespace

bool ChunkBits::empty() const
{
  return std::all_of(words.begin(), words.end(), [](uint64_t w) {return w == 0;});
}

OccupancyChunk::OccupancyChunk(const ChunkBits & b, double resolution)
: bits(b)
{
  const double size = resolution * ChunkBits::kSize;
  min = Eigen::Vector3d(b.key.x, b.key.y, b.key.z) * size;
  max = min + Eigen::Vector3d::Constant(size);
  for (const uint64_t w : b.words) {count += static_cast<uint32_t>(std::popcount(w));}
  centres.reserve(count);
  forEachBit(b, [&](const CoordT & c) {
      centres.emplace_back((c.x + 0.5) * resolution, (c.y + 0.5) * resolution, (c.z + 0.5) * resolution);
    });
}

MapCell::MapCell()
: flags(kUnseen), probability_log(Bonxai::ProbabilisticMap::UnknownProbability)
{}

// ============================================================================
// OccupancySnapshot
// ============================================================================

OccupancySnapshot::OccupancySnapshot(double resolution, bool tracks_seen)
: resolution_(resolution), tracks_seen_(tracks_seen)
{}

OccupancySnapshot::OccupancySnapshot(double resolution, const std::vector<CoordT> & occupied)
: resolution_(resolution)
{
  std::unordered_map<CoordT, ChunkBits, CoordHash> chunks;
  for (const auto & c : occupied) {
    const CoordT key = ChunkBits::keyOf(c);
    auto [it, inserted] = chunks.try_emplace(key);
    if (inserted) {it->second.key = key;}
    it->second.set(c, true);
  }
  std::vector<ChunkBits> list;
  list.reserve(chunks.size());
  for (auto & [key, bits] : chunks) {list.push_back(bits);}
  replace(list, {});
}

void OccupancySnapshot::replace(
  const std::vector<ChunkBits> & changed, const std::vector<ChunkBits> & seen_changed)
{
  occupied_.replace(
    changed,
    [this](const ChunkBits & bits) {
      return bits.empty() ? nullptr : std::make_shared<const OccupancyChunk>(bits, resolution_);
    },
    [this](const OccupancyChunk & c) {count_ -= c.count;},
    [this](const OccupancyChunk & c) {count_ += c.count;});
  if (!seen_changed.empty()) {
    tracks_seen_ = true;
    seen_.replace(
      seen_changed,
      [](const ChunkBits & bits) {
        return bits.empty() ? nullptr : std::make_shared<const ChunkBits>(bits);
      },
      [](const ChunkBits &) {}, [](const ChunkBits &) {});
  }
}

std::shared_ptr<const OccupancySnapshot> OccupancySnapshot::withChunks(
  const std::vector<ChunkBits> & changed, const std::vector<ChunkBits> & seen_changed) const
{
  auto s = std::make_shared<OccupancySnapshot>(*this);  // shares every region
  s->replace(changed, seen_changed);
  return s;
}

std::vector<CoordT> OccupancySnapshot::voxels() const
{
  std::vector<CoordT> out;
  out.reserve(count_);
  forEachChunk([&out](const OccupancyChunk & c) {
      forEachBit(c.bits, [&out](const CoordT & v) {out.push_back(v);});
      return true;
    });
  return out;
}

bool OccupancySnapshot::isOccupied(const CoordT & c) const
{
  const auto * ch = chunk(ChunkBits::keyOf(c));
  return ch && ch->bits.test(c);
}

bool OccupancySnapshot::isSeen(const CoordT & c) const
{
  const auto * ch = seen_.get(ChunkBits::keyOf(c));
  return ch && ch->test(c);
}

namespace
{

// Visits the chunks a box of voxels [lo, hi] overlaps, with the box's part of each as one
// bit mask per z layer: f(key, chunk pointer or null, mask, z0, z1) returns false to stop.
template<typename ChunkT, typename F>
void forEachChunkInBox(
  const ChunkLayer<ChunkT> & layer, const CoordT & lo, const CoordT & hi, F && f)
{
  constexpr int n = ChunkBits::kSize;
  const CoordT klo = ChunkBits::keyOf(lo), khi = ChunkBits::keyOf(hi);
  // Neighbouring chunks are usually in the same region: look it up once.
  using Region = typename ChunkLayer<ChunkT>::Region;
  const Region * region = nullptr;
  CoordT region_key{0, 0, 0};
  bool have_region = false;
  for (int32_t kz = klo.z; kz <= khi.z; ++kz) {
    const int z0 = std::max(lo.z, kz * n) - kz * n, z1 = std::min(hi.z, kz * n + n - 1) - kz * n;
    for (int32_t ky = klo.y; ky <= khi.y; ++ky) {
      const int y0 = std::max(lo.y, ky * n) - ky * n, y1 = std::min(hi.y, ky * n + n - 1) - ky * n;
      for (int32_t kx = klo.x; kx <= khi.x; ++kx) {
        const CoordT key{kx, ky, kz};
        const CoordT rk = ChunkLayer<ChunkT>::regionKeyOf(key);
        if (!have_region || rk != region_key) {
          region = layer.region(rk);
          region_key = rk;
          have_region = true;
        }
        const ChunkT * ch = region ? region->slots[ChunkLayer<ChunkT>::slotOf(key)].get() : nullptr;
        const int x0 = std::max(lo.x, kx * n) - kx * n, x1 = std::min(hi.x, kx * n + n - 1) - kx * n;
        const uint64_t row = ((uint64_t{1} << (x1 - x0 + 1)) - 1) << x0;
        uint64_t mask = 0;
        for (int y = y0; y <= y1; ++y) {mask |= row << (n * y);}
        if (!f(ch, mask, z0, z1)) {return;}
      }
    }
  }
}

}  // namespace

bool OccupancySnapshot::anyOccupied(const CoordT & lo, const CoordT & hi) const
{
  bool any = false;
  forEachChunkInBox(
    occupied_, lo, hi, [&any](const OccupancyChunk * ch, uint64_t mask, int z0, int z1) {
      if (!ch) {return true;}
      for (int z = z0; z <= z1; ++z) {
        if (ch->bits.words[z] & mask) {
          any = true;
          return false;
        }
      }
      return true;
    });
  return any;
}

bool OccupancySnapshot::allSeen(const CoordT & lo, const CoordT & hi) const
{
  if (!tracks_seen_) {return false;}
  bool all = true;
  forEachChunkInBox(
    seen_, lo, hi, [&all](const ChunkBits * ch, uint64_t mask, int z0, int z1) {
      for (int z = z0; z <= z1 && all; ++z) {
        all = ch && (ch->words[z] & mask) == mask;
      }
      return all;
    });
  return all;
}

size_t OccupancySnapshot::countSeen(const CoordT & lo, const CoordT & hi) const
{
  if (!tracks_seen_) {return 0;}
  size_t n = 0;
  forEachChunkInBox(
    seen_, lo, hi, [&n](const ChunkBits * ch, uint64_t mask, int z0, int z1) {
      if (!ch) {return true;}
      for (int z = z0; z <= z1; ++z) {n += static_cast<size_t>(__builtin_popcountll(ch->words[z] & mask));}
      return true;
    });
  return n;
}

// ============================================================================
// OccupancyMap
// ============================================================================

OccupancyMap::OccupancyMap(const MapOptions & options)
: options_(options)
{
  using PM = Bonxai::ProbabilisticMap;
  hit_ = PM::logods(static_cast<float>(options_.prob_hit));
  miss_ = PM::logods(static_cast<float>(options_.prob_miss));
  clamp_min_ = PM::logods(static_cast<float>(options_.clamp_min));
  clamp_max_ = PM::logods(static_cast<float>(options_.clamp_max));
  threshold_ = PM::logods(0.5f);
  reset();
}

OccupancyMap::~OccupancyMap() = default;

void OccupancyMap::reset()
{
  grid_ = std::make_unique<Grid>(options_.resolution);
  dirty_.clear();
  seen_dirty_.clear();
  snapshot_ = std::make_shared<const OccupancySnapshot>(options_.resolution, true);
}

size_t OccupancyMap::insert(
  const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & origin,
  const std::vector<Eigen::Vector3d> & free_ends)
{
  if (!origin.allFinite()) {return 0;}
  filtered_.clear();
  clipped_.clear();
  filtered_.reserve(points.size());
  const bool origin_in_band = origin.z() >= options_.min_z && origin.z() <= options_.max_z;
  for (const auto & p : points) {
    if (!p.allFinite()) {continue;}
    if (p.z() >= options_.min_z && p.z() <= options_.max_z) {
      filtered_.push_back(p);
    } else if (options_.clear_to_band && origin_in_band) {
      // Where the ray leaves the band: a free endpoint (it clears, it does not hit).
      const double bound = p.z() < options_.min_z ? options_.min_z : options_.max_z;
      const double t = (bound - origin.z()) / (p.z() - origin.z());
      clipped_.push_back(origin + (p - origin) * std::clamp(t, 0.0, 1.0));
    }
  }
  for (const auto & p : free_ends) {
    if (!p.allFinite() || !origin_in_band) {continue;}
    if (p.z() >= options_.min_z && p.z() <= options_.max_z) {
      clipped_.push_back(p);
    } else if (options_.clear_to_band) {
      const double bound = p.z() < options_.min_z ? options_.min_z : options_.max_z;
      const double t = (bound - origin.z()) / (p.z() - origin.z());
      clipped_.push_back(origin + (p - origin) * std::clamp(t, 0.0, 1.0));
    }
  }
  if (filtered_.empty() && clipped_.empty()) {return 0;}

  auto accessor = grid_->createAccessor();
  const auto coordOf = [this](const Eigen::Vector3d & p) {return grid_->posToCoord(p.x(), p.y(), p.z());};
  // The cell, created if the lidar had never reached it (its chunk's seen bits change).
  const auto cellOf = [this, &accessor](const CoordT & c) {
      MapCell * cell = accessor.value(c, false);
      if (!cell) {
        cell = accessor.value(c, true);
        seen_dirty_.insert(ChunkBits::keyOf(c));
      }
      return cell;
    };
  // A probability update that also notes the chunk when the voxel changes state.
  const auto apply = [this](const CoordT & c, MapCell * cell, int32_t delta) {
      const bool was = occupied(*cell);
      cell->probability_log = std::clamp(cell->probability_log + delta, clamp_min_, clamp_max_);
      if (occupied(*cell) != was) {dirty_.insert(ChunkBits::keyOf(c));}
    };

  // Endpoints: hits within max_range, a miss at max_range along longer rays; the rays clipped
  // at the band are misses too.
  const double max_range_sqr = options_.max_range * options_.max_range;
  const size_t n_hits = filtered_.size();
  filtered_.insert(filtered_.end(), clipped_.begin(), clipped_.end());
  for (size_t i = 0; i < filtered_.size(); ++i) {
    const Eigen::Vector3d & p = filtered_[i];
    const Eigen::Vector3d v = p - origin;
    const double d2 = v.squaredNorm();
    if (d2 < 1e-12) {continue;}
    const bool hit = d2 < max_range_sqr && i < n_hits;
    const bool in_range = d2 < max_range_sqr;
    const CoordT c = coordOf(in_range ? p : Eigen::Vector3d(origin + v / std::sqrt(d2) * options_.max_range));
    const bool existed = accessor.value(c, false) != nullptr;
    MapCell * cell = cellOf(c);
    if (cell->flags == MapCell::kUnseen) {
      ray_targets_.push_back({c, cell, existed});
      cell->flags = MapCell::kFree;
    }
    if (hit) {cell->flags = MapCell::kHit;}  // a hit wins over a miss within one scan
  }

  // Free space along the rays: one miss per traversed voxel that is no endpoint.
  const auto visit = [&](const CoordT & c) {
      MapCell * cell = cellOf(c);
      if (cell->flags == MapCell::kUnseen) {
        cell->flags = MapCell::kFree;
        apply(c, cell, miss_);
        traversed_.push_back(cell);
      }
      return true;
    };
  const CoordT c_origin = coordOf(origin);
  for (const auto & [c_end, cell, existed] : ray_targets_) {
    if (options_.exact_rays) {
      Bonxai::ExactRayIterator(origin, c_origin, c_end, options_.resolution, visit);
    } else {
      Bonxai::RayIterator(c_origin, c_end, visit);
    }
  }
  appeared_.clear();
  for (const auto & [c, cell, existed] : ray_targets_) {
    const bool was = occupied(*cell);
    apply(c, cell, cell->flags == MapCell::kHit ? hit_ : miss_);
    if (existed && !was && occupied(*cell)) {appeared_.push_back(c);}
  }
  // Under an obstacle that appeared in space seen free: unseen again, down to
  // unsee_below_new, unless this scan saw through it (its flags are still set here) or an
  // occupied voxel comes first. Rays and endpoints are all applied: no cell pointer of this
  // scan is invalidated (setCellOff only clears the cell's bit).
  if (options_.unsee_below_new > 0.0 && !appeared_.empty()) {
    const int32_t depth = static_cast<int32_t>(std::ceil(options_.unsee_below_new / options_.resolution));
    const int32_t z_min = static_cast<int32_t>(std::floor(options_.min_z / options_.resolution));
    const double range2 = options_.unsee_max_range * options_.unsee_max_range;
    // An existing surface: occupied now, and not one of the voxels that turned occupied in
    // this scan (those are the new thing itself).
    std::unordered_set<CoordT, CoordHash> fresh(appeared_.begin(), appeared_.end());
    const auto surface = [&](const CoordT & c) {
        const MapCell * cell = accessor.value(c, false);
        return cell && occupied(*cell) && !fresh.count(c);
      };
    const auto besideSurface = [&](const CoordT & c) {
        return surface({c.x + 1, c.y, c.z}) || surface({c.x - 1, c.y, c.z}) ||
               surface({c.x, c.y + 1, c.z}) || surface({c.x, c.y - 1, c.z});
      };
    for (const CoordT & top : appeared_) {
      const double dx = (top.x + 0.5) * options_.resolution - origin.x();
      const double dy = (top.y + 0.5) * options_.resolution - origin.y();
      if (dx * dx + dy * dy > range2 || besideSurface(top)) {continue;}
      for (int32_t z = top.z - 1; z >= std::max(top.z - depth, z_min); --z) {
        const CoordT c{top.x, top.y, z};
        MapCell * cell = accessor.value(c, false);
        if (!cell) {continue;}  // unseen already
        if (occupied(*cell) || cell->flags != MapCell::kUnseen || besideSurface(c)) {break;}
        accessor.setCellOff(c);
        seen_dirty_.insert(ChunkBits::keyOf(c));
        ++unseen_below_new_;
      }
    }
  }
  for (const auto & target : ray_targets_) {target.cell->flags = MapCell::kUnseen;}
  for (MapCell * cell : traversed_) {cell->flags = MapCell::kUnseen;}
  ray_targets_.clear();
  traversed_.clear();
  return n_hits;
}

ChunkBits OccupancyMap::readSeenChunk(const CoordT & key) const
{
  ChunkBits bits;
  bits.key = key;
  auto accessor = grid_->createConstAccessor();
  constexpr int n = ChunkBits::kSize;
  const auto * leaf = accessor.getLeafGrid(CoordT{key.x * n, key.y * n, key.z * n});
  if (!leaf) {return bits;}
  // Same bit layout as the leaf's mask (x | y << 3 | z << 6).
  for (size_t w = 0; w < bits.words.size(); ++w) {bits.words[w] = leaf->mask().getWord(w);}
  return bits;
}

ChunkBits OccupancyMap::readChunk(const CoordT & key) const
{
  // A chunk is exactly one Bonxai leaf (8^3 voxels, same alignment).
  static_assert(Bonxai::StaticShape<>::LEAF_BITS == ChunkBits::kBits);
  ChunkBits bits;
  bits.key = key;
  auto accessor = grid_->createConstAccessor();
  constexpr int n = ChunkBits::kSize;
  const auto * leaf = accessor.getLeafGrid(CoordT{key.x * n, key.y * n, key.z * n});
  if (!leaf) {return bits;}
  for (auto it = leaf->mask().beginOn(); it; ++it) {
    const uint32_t i = *it;  // x | y << 3 | z << 6
    if (occupied(leaf->cell(i))) {bits.words[i >> 6] |= uint64_t{1} << (i & 63);}
  }
  return bits;
}

std::shared_ptr<const OccupancySnapshot> OccupancyMap::snapshot(MapDelta * delta)
{
  if (delta) {delta->clear();}
  if (dirty_.empty() && seen_dirty_.empty()) {return snapshot_;}
  std::vector<ChunkBits> seen_changed;
  seen_changed.reserve(seen_dirty_.size());
  for (const auto & key : seen_dirty_) {
    ChunkBits now = readSeenChunk(key);
    const ChunkBits * old = snapshot_->seenChunk(key);
    if (old ? now.words == old->words : now.empty()) {continue;}
    seen_changed.push_back(now);
  }
  seen_dirty_.clear();
  if (delta) {delta->seen = seen_changed;}
  std::vector<ChunkBits> changed;
  changed.reserve(dirty_.size());
  for (const auto & key : dirty_) {
    ChunkBits now = readChunk(key);
    const OccupancyChunk * old = snapshot_->chunk(key);
    ChunkBits before;
    before.key = key;
    if (old) {before = old->bits;}
    if (now.words == before.words) {continue;}  // changed back since the last snapshot
    if (delta) {
      ChunkBits added = now, removed = before;
      for (int z = 0; z < ChunkBits::kSize; ++z) {
        added.words[z] &= ~before.words[z];
        removed.words[z] &= ~now.words[z];
      }
      forEachBit(added, [delta](const CoordT & c) {delta->added.push_back(c);});
      forEachBit(removed, [delta](const CoordT & c) {delta->removed.push_back(c);});
    }
    changed.push_back(now);
  }
  dirty_.clear();
  if (!changed.empty() || !seen_changed.empty()) {
    snapshot_ = snapshot_->withChunks(changed, seen_changed);
  }
  return snapshot_;
}

size_t OccupancyMap::memoryUsage() const
{
  return grid_->memUsage();
}

void OccupancyMap::save(const std::string & filename) const
{
  std::ofstream out(filename, std::ios::binary);
  if (!out) {throw std::runtime_error("cannot write " + filename);}
  Bonxai::Serialize(out, *grid_);
  if (!out) {throw std::runtime_error("error writing " + filename);}
}

void OccupancyMap::load(const std::string & filename)
{
  std::ifstream in(filename, std::ios::binary);
  if (!in) {throw std::runtime_error("cannot read " + filename);}
  std::string header;
  std::getline(in, header);
  Bonxai::HeaderInfo info;
  try {
    info = Bonxai::GetHeaderInfo(header);
  } catch (const std::exception & e) {
    throw std::runtime_error(filename + " is not a Bonxai map: " + e.what());
  }
  if (std::abs(info.resolution - options_.resolution) > 1e-9) {
    throw std::runtime_error(
      filename + " has " + std::to_string(info.resolution) + " m voxels, the map uses " +
      std::to_string(options_.resolution) + " m");
  }
  auto grid = std::make_unique<Grid>(Bonxai::Deserialize<MapCell, Bonxai::StaticShape<>>(in, info));
  grid_ = std::move(grid);
  markAllChunks();
}

void OccupancyMap::markAllChunks()
{
  // Start from an empty snapshot and rebuild every chunk with an occupied or seen voxel.
  snapshot_ = std::make_shared<const OccupancySnapshot>(options_.resolution, true);
  dirty_.clear();
  seen_dirty_.clear();
  grid_->forEachCell([this](const MapCell & cell, const CoordT & c) {
      const CoordT key = ChunkBits::keyOf(c);
      seen_dirty_.insert(key);
      if (occupied(cell)) {dirty_.insert(key);}
    });
}

size_t OccupancyMap::forget(const Eigen::Vector3d & centre, double radius)
{
  if (!centre.allFinite() || !(radius > 0.0)) {return 0;}
  // A root block of the grid spans 2^LOG2_N voxels per axis, from its key (a coordinate).
  constexpr int32_t kRootVoxels = 1 << Bonxai::StaticShape<>::LOG2_N;
  constexpr int32_t kInnerBits = Bonxai::StaticShape<>::INNER_BITS;
  constexpr int32_t kInnerMask = (1 << kInnerBits) - 1;
  const double res = options_.resolution;
  const double r2 = radius * radius;
  size_t forgotten = 0;
  for (auto & [key, inner] : grid_->rootMap()) {
    const double x0 = key.x * res, y0 = key.y * res;
    const double x1 = x0 + kRootVoxels * res, y1 = y0 + kRootVoxels * res;
    const double dx = std::max({x0 - centre.x(), centre.x() - x1, 0.0});
    const double dy = std::max({y0 - centre.y(), centre.y() - y1, 0.0});
    if (dx * dx + dy * dy <= r2) {continue;}
    for (auto it = inner.mask().beginOn(); it; ++it) {
      const int32_t i = static_cast<int32_t>(*it);
      auto & leaf = inner.cell(i);
      if (!leaf) {continue;}
      const CoordT chunk_key{
        (key.x >> ChunkBits::kBits) + (i & kInnerMask),
        (key.y >> ChunkBits::kBits) + ((i >> kInnerBits) & kInnerMask),
        (key.z >> ChunkBits::kBits) + ((i >> (2 * kInnerBits)) & kInnerMask)};
      for (auto c = leaf->mask().beginOn(); c; ++c) {
        if (occupied(leaf->cell(*c))) {
          dirty_.insert(chunk_key);
          break;
        }
      }
      forgotten += leaf->mask().countOn();
      seen_dirty_.insert(chunk_key);
      for (uint32_t w = 0; w < leaf->mask().wordCount(); ++w) {leaf->mask().setWord(w, 0);}
    }
  }
  if (forgotten > 0) {grid_->releaseUnusedMemory();}
  return forgotten;
}

size_t OccupancyMap::clearBox(const Eigen::Vector3d & min, const Eigen::Vector3d & max)
{
  if (!min.allFinite() || !max.allFinite() || (max - min).minCoeff() < 0.0) {return 0;}
  const CoordT lo = grid_->posToCoord(min.x(), min.y(), min.z());
  const CoordT hi = grid_->posToCoord(max.x(), max.y(), max.z());
  // A moving object is a few metres at most: refuse boxes that would take seconds.
  const int64_t n = int64_t{hi.x - lo.x + 1} * (hi.y - lo.y + 1) * (hi.z - lo.z + 1);
  if (n > 2'000'000) {return 0;}
  const auto & snap = *snapshot_;
  auto accessor = grid_->createAccessor();
  size_t cleared = 0;
  for (int32_t z = lo.z; z <= hi.z; ++z) {
    for (int32_t y = lo.y; y <= hi.y; ++y) {
      for (int32_t x = lo.x; x <= hi.x; ++x) {
        const CoordT c{x, y, z};
        // Skip empty chunks cheaply: the last snapshot plus the chunks changed since.
        const CoordT key = ChunkBits::keyOf(c);
        if (!snap.chunk(key) && !dirty_.count(key)) {continue;}
        MapCell * cell = accessor.value(c, false);
        if (cell && occupied(*cell)) {
          // Unseen again, not "seen, unknown": the space is not known to be free either.
          accessor.setCellOff(c);
          dirty_.insert(key);
          seen_dirty_.insert(key);
          ++cleared;
        }
      }
    }
  }
  return cleared;
}

}  // namespace uav_nav_core
