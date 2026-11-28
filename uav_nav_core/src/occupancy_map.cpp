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

OccupancySnapshot::OccupancySnapshot(double resolution)
: resolution_(resolution)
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
  replace(list);
}

void OccupancySnapshot::replace(const std::vector<ChunkBits> & changed)
{
  // Regions copied by this call (copy on write: the old ones may be shared).
  std::unordered_map<CoordT, std::shared_ptr<Region>, CoordHash> copied;
  for (const auto & bits : changed) {
    const CoordT rk = regionKeyOf(bits.key);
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
      count_ -= slot->count;
      --chunk_count_;
      --region.chunks;
    }
    slot.reset();
    if (!bits.empty()) {
      slot = std::make_shared<const OccupancyChunk>(bits, resolution_);
      count_ += slot->count;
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

std::shared_ptr<const OccupancySnapshot> OccupancySnapshot::withChunks(
  const std::vector<ChunkBits> & changed) const
{
  auto s = std::make_shared<OccupancySnapshot>(*this);  // shares every region
  s->replace(changed);
  return s;
}

const OccupancyChunk * OccupancySnapshot::chunk(const CoordT & key) const
{
  const auto it = regions_.find(regionKeyOf(key));
  return it == regions_.end() ? nullptr : it->second->slots[slotOf(key)].get();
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

bool OccupancySnapshot::anyOccupied(const CoordT & lo, const CoordT & hi) const
{
  constexpr int n = ChunkBits::kSize;
  const CoordT klo = ChunkBits::keyOf(lo), khi = ChunkBits::keyOf(hi);
  // Neighbouring chunks are usually in the same region: look it up once.
  const Region * region = nullptr;
  CoordT region_key{0, 0, 0};
  bool have_region = false;
  for (int32_t kz = klo.z; kz <= khi.z; ++kz) {
    const int z0 = std::max(lo.z, kz * n) - kz * n, z1 = std::min(hi.z, kz * n + n - 1) - kz * n;
    for (int32_t ky = klo.y; ky <= khi.y; ++ky) {
      const int y0 = std::max(lo.y, ky * n) - ky * n, y1 = std::min(hi.y, ky * n + n - 1) - ky * n;
      for (int32_t kx = klo.x; kx <= khi.x; ++kx) {
        const CoordT key{kx, ky, kz};
        const CoordT rk = regionKeyOf(key);
        if (!have_region || rk != region_key) {
          const auto it = regions_.find(rk);
          region = it == regions_.end() ? nullptr : it->second.get();
          region_key = rk;
          have_region = true;
        }
        if (!region) {continue;}
        const auto & ch = region->slots[slotOf(key)];
        if (!ch) {continue;}
        // The part of the box inside this chunk, as one mask per z layer.
        const int x0 = std::max(lo.x, kx * n) - kx * n, x1 = std::min(hi.x, kx * n + n - 1) - kx * n;
        const uint64_t row = ((uint64_t{1} << (x1 - x0 + 1)) - 1) << x0;
        uint64_t mask = 0;
        for (int y = y0; y <= y1; ++y) {mask |= row << (n * y);}
        for (int z = z0; z <= z1; ++z) {
          if (ch->bits.words[z] & mask) {return true;}
        }
      }
    }
  }
  return false;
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
  snapshot_ = std::make_shared<const OccupancySnapshot>(options_.resolution);
}

size_t OccupancyMap::insert(
  const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & origin)
{
  if (!origin.allFinite()) {return 0;}
  filtered_.clear();
  filtered_.reserve(points.size());
  for (const auto & p : points) {
    if (p.allFinite() && p.z() >= options_.min_z && p.z() <= options_.max_z) {
      filtered_.push_back(p);
    }
  }
  if (filtered_.empty()) {return 0;}

  auto accessor = grid_->createAccessor();
  const auto coordOf = [this](const Eigen::Vector3d & p) {return grid_->posToCoord(p.x(), p.y(), p.z());};
  // A probability update that also notes the chunk when the voxel changes state.
  const auto apply = [this](const CoordT & c, MapCell * cell, int32_t delta) {
      const bool was = occupied(*cell);
      cell->probability_log = std::clamp(cell->probability_log + delta, clamp_min_, clamp_max_);
      if (occupied(*cell) != was) {dirty_.insert(ChunkBits::keyOf(c));}
    };

  // Endpoints: hits within max_range, a miss at max_range along longer rays.
  const double max_range_sqr = options_.max_range * options_.max_range;
  for (const auto & p : filtered_) {
    const Eigen::Vector3d v = p - origin;
    const double d2 = v.squaredNorm();
    const bool hit = d2 < max_range_sqr;
    const CoordT c = coordOf(hit ? p : Eigen::Vector3d(origin + v / std::sqrt(d2) * options_.max_range));
    MapCell * cell = accessor.value(c, true);
    if (cell->flags == MapCell::kUnseen) {
      ray_targets_.emplace_back(c, cell);
      cell->flags = MapCell::kFree;
    }
    if (hit) {cell->flags = MapCell::kHit;}  // a hit wins over a miss within one scan
  }

  // Free space along the rays: one miss per traversed voxel that is no endpoint.
  const auto visit = [&](const CoordT & c) {
      MapCell * cell = accessor.value(c, true);
      if (cell->flags == MapCell::kUnseen) {
        cell->flags = MapCell::kFree;
        apply(c, cell, miss_);
        traversed_.push_back(cell);
      }
      return true;
    };
  const CoordT c_origin = coordOf(origin);
  for (const auto & [c_end, cell] : ray_targets_) {
    if (options_.exact_rays) {
      Bonxai::ExactRayIterator(origin, c_origin, c_end, options_.resolution, visit);
    } else {
      Bonxai::RayIterator(c_origin, c_end, visit);
    }
  }
  for (const auto & [c, cell] : ray_targets_) {
    apply(c, cell, cell->flags == MapCell::kHit ? hit_ : miss_);
    cell->flags = MapCell::kUnseen;
  }
  for (MapCell * cell : traversed_) {cell->flags = MapCell::kUnseen;}
  ray_targets_.clear();
  traversed_.clear();
  return filtered_.size();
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
  if (dirty_.empty()) {return snapshot_;}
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
  if (!changed.empty()) {snapshot_ = snapshot_->withChunks(changed);}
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
  // Start from an empty snapshot and rebuild every chunk with an occupied voxel.
  snapshot_ = std::make_shared<const OccupancySnapshot>(options_.resolution);
  dirty_.clear();
  grid_->forEachCell([this](const MapCell & cell, const CoordT & c) {
      if (occupied(cell)) {dirty_.insert(ChunkBits::keyOf(c));}
    });
}

}  // namespace uav_nav_core
