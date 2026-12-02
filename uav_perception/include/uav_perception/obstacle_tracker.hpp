// Moving-object detection and tracking on lidar scans, without ROS.
//
// Every scan (points in the map frame, ground already removed) is cut into clusters: groups of
// points whose cluster_resolution grid cells touch. Clusters larger than max_size (walls, big
// structures) are static by construction and never tracked, nor are clusters narrower than
// min_size_xy: single lidar columns, the strips a wall falls apart into at grazing angles.
// The others are matched to the tracks of the previous scans (nearest predicted position
// within the gate) and each track follows its cluster with an alpha-beta filter on the centre
// of its box. A lidar sees only
// the faces turned towards it, and which faces those are changes as object and drone move:
// the box is kept at the largest size seen over trail_time, and placed against the face
// nearest the sensor when less of it is in view, so the centre does not slide with the view.
//
// A track is called moving once it has been seen confirm_hits times and has confirm_votes
// votes: each scan that passes the tests adds one, each that fails takes one away (see
// nextVotes). A scan passes when it is faster than min_speed, it has moved min_displacement from where it was
// first seen, enough of its points (min_free_fraction) stand deep in space the map had seen
// free, and its box grown by structure_margin touches nothing that map had occupied. "The map"
// is the one of map_lag seconds ago: a moving object has since left the space it stood in
// then, and its own voxels, mapped while it was not yet known to be moving, are not in it yet.
// (Free space also counts if the map was free there when the track started, when that map is
// older: a slow object.) A point stands deep in free space when its voxel and the 4
// horizontal neighbours were seen and not occupied, and the neighbours above
// and below were not occupied (unseen is fine there: the lidar's rings leave unseen layers
// between them). The tests tell real motion from a static surface whose visible part slides as
// the drone moves: a solid object never stands in space the lidar has seen through, and the
// neighbour and structure tests keep pose jitter, which pushes a wall's points a voxel off its
// face or above its top, from counting. Once moving, a track stays moving until it is lost (a
// person who stops is still a person); a moving track out of view is kept for coast_time, at
// the position its velocity predicts (Track::predicted), and for hidden_coast_time while that
// position is in the blind zone below the lidar's view (a person close under the drone). A
// view of only part of its height (the top of a person at the lower edge of the view) does
// not move a track's estimate, and its velocity changes by max_accel * dt at most per scan.
// Scans taken while the sensor turns or climbs fast (steady = false) do not count as votes.
//
// A track is floating (an object flying, Track::floating) once floating_confirm scans in a
// row showed empty space under it: its bottom at least floating_clearance above ground_z,
// at least view_margin above the lower edge of the lidar's view there (a person whose legs
// are below the view ends at that edge, and does not count), and no point of the scan under
// its footprint between that edge and its bottom. A scan with something under it clears it;
// a scan that cannot tell (a partial view, the bottom at the edge of the view) leaves it.
// The planner and controller keep a floating object's box as it is, others reach the ground.
#ifndef UAV_PERCEPTION__OBSTACLE_TRACKER_HPP_
#define UAV_PERCEPTION__OBSTACLE_TRACKER_HPP_

#include <cstddef>
#include <algorithm>
#include <cstdint>
#include <deque>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "uav_nav_core/occupancy_map.hpp"

namespace uav_perception
{

struct TrackerOptions
{
  double cluster_resolution{0.25};  // [m] grid cell of the clustering
  size_t min_points{6};             // smaller clusters are noise
  double max_size_xy{2.5};          // [m] larger clusters are static structures
  // [m] narrower ones (both horizontal extents) are single lidar columns: the strips a wall
  // falls apart into at grazing angles, which slide along with the drone.
  double min_size_xy{0.15};
  double max_size_z{3.0};           // [m]
  double gate{1.0};                 // [m] match radius around the predicted position
  double max_speed{6.0};            // [m/s] faster estimates are clamped
  double max_accel{4.0};            // [m/s^2] the velocity changes by this * dt at most
  double alpha{0.6};                // filter gain on the position
  double beta{0.25};                // filter gain on the velocity
  int confirm_hits{4};              // scans before a track can be called moving
  int confirm_votes{3};             // votes needed: passing scans minus failing ones
  double min_speed{0.3};            // [m/s]
  double min_displacement{0.5};     // [m] from where it was first seen (horizontal)
  double min_free_fraction{0.3};    // of its points deep in space the map had seen free
  double map_lag{2.0};              // [s] age of the map the tests use
  double structure_margin{0.3};     // [m] around its box: no voxel of that map occupied
  double max_missed_time{1.0};      // [s] tracks not seen for this long are dropped
  double coast_time{2.0};           // [s] the same for moving tracks
  // [s] ... and for moving tracks predicted inside the blind zone below the lidar's view
  // (box top under the lower edge of the vertical field of view, fov_down)
  double hidden_coast_time{8.0};
  double fov_down{0.2618};          // [rad] lower edge of the lidar's view below horizontal
  // A cluster less tall than this fraction of the track's box is a partial view (the top of a
  // person above the lower edge of the view): it does not move the estimate.
  double partial_view_fraction{0.5};
  double trail_time{2.0};           // [s] covered by Track::trail
  double ground_z{0.0};             // [m] ground level in the map frame
  double floating_clearance{1.0};   // [m] a floating object's bottom is this far above ground_z
  double view_margin{0.3};          // [m] ... and above the lower edge of the lidar's view
  int floating_confirm{3};          // scans in a row with nothing under it
};

struct Cluster
{
  Eigen::Vector3d min, max, centroid;
  std::vector<size_t> points;  // indices into the scan
  bool trackable{false};       // within the size limits
};

struct Track
{
  uint32_t id{0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};  // filtered centroid
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};      // largest extent seen over trail_time
  Eigen::Vector3d centre{Eigen::Vector3d::Zero()};    // box centre measured in the last scan
  Eigen::Vector3d first_position{Eigen::Vector3d::Zero()};
  double first_time{0.0}, last_time{0.0};
  int hits{0};
  int votes{0};  // passing scans minus failing ones (never below 0), see nextVotes
  int partial_views{0};  // scans that saw only part of its height
  bool moving{false};
  double free_fraction{0.0};  // of the last cluster, see TrackerOptions::min_free_fraction
  bool near_structure{false};  // its box touched the map's occupied voxels (last scan)
  int floating_scans{0};       // scans in a row that showed empty space under it
  int grounded_scans{0};       // scans in a row that showed something under it (or too low)
  // floating_confirm scans in a row with empty space under it: an object flying; and as many
  // in a row with something under it before it is not any more (a stray point under a
  // flying ball turned it into an object from the ground up for one scan, and the drone,
  // dodging over what then reached the ground, climbed through the ball).
  bool floating{false};
  // The map when the track started (used when it is older than the lagged one).
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> birth_map;
  double birth_map_time{0.0};
  std::deque<std::pair<double, Eigen::AlignedBox3d>> trail;  // its boxes over trail_time
  std::deque<std::pair<double, Eigen::Vector3d>> extents;    // cluster extents over trail_time

  Eigen::AlignedBox3d box() const {return {centre - 0.5 * size, centre + 0.5 * size};}
  // Box centre at time t: the last measured one moved on at the velocity (out of view).
  Eigen::Vector3d predicted(double t) const {return centre + velocity * std::max(0.0, t - last_time);}
  Eigen::AlignedBox3d trailBox() const;
};

// The vote count after a scan: a pass adds one, a failure takes one away (not to 0: a person
// seen with one or two lidar rings from afar passes the free-space test on some scans and
// not on others, and a reset on every miss kept it from ever being confirmed while it walked
// up to the drone). A static surface fails far more often than it passes, so its count stays
// near 0. Unsteady scans (fast turn or climb) leave it as it is.
inline int nextVotes(int votes, bool vote, bool steady)
{
  if (!steady) {return votes;}
  return vote ? votes + 1 : std::max(0, votes - 1);
}

// What is published for a moving track at time t.
struct PublishedObstacle
{
  Eigen::Vector3d centre{Eigen::Vector3d::Zero()};
  Eigen::Vector3d size{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
};

// The track's box at t. Seen in this scan: its box and velocity. Out of view since
// last_time: from where it was last seen to where its velocity predicts it (it may have
// stopped or turned back: a ball near the end of its swing, under the drone and out of the
// lidar's view, was published where it would have been had it flown on, and the drone came
// back down onto it), grown horizontally by coast_growth * speed * time unseen per side.
// A vertical speed under vertical_deadband is taken as 0: a few lidar rows (2 degrees
// apart) across a flying object make up +-0.5 m/s as the drone climbs or sinks past it, and
// its box swept along that reached down to the floor.
PublishedObstacle publishedObstacle(
  const Track & tr, double t, double coast_growth, double vertical_deadband);

class ObstacleTracker
{
public:
  explicit ObstacleTracker(const TrackerOptions & options = TrackerOptions());

  // One scan taken at t [s] from `sensor` (both in the map frame). `map` (may be null) is
  // the latest static map, with its seen layer. `steady`: false while the sensor turns or
  // climbs fast, when its pose (and so the scan's place in the map) is least certain; such
  // scans do not count towards calling a track moving. Returns one flag per point: true if it
  // belongs to a moving object.
  std::vector<uint8_t> update(
    double t, const std::vector<Eigen::Vector3d> & points, const Eigen::Vector3d & sensor,
    const std::shared_ptr<const uav_nav_core::OccupancySnapshot> & map, bool steady = true);
  // The track's predicted box at t lies in the blind zone below the lidar's view.
  bool hiddenBelowView(const Track & tr, double t, const Eigen::Vector3d & sensor) const;

  const std::vector<Track> & tracks() const {return tracks_;}
  std::vector<Track> moving() const;
  // One flag per point of another sensor's scan at t (the front depth camera's): true if it
  // lies in a moving object's box where that object is predicted at t, grown by margin per
  // side, and horizontally by coast_growth * speed * the time since it was last seen. Such
  // points are not mapped; the tracker itself only follows the main scan.
  std::vector<uint8_t> inMovingObjects(
    const std::vector<Eigen::Vector3d> & points, double t, double margin,
    double coast_growth = 0.0) const;
  const std::vector<Cluster> & clusters() const {return clusters_;}
  const TrackerOptions & options() const {return options_;}
  void reset();

private:
  void cluster(const std::vector<Eigen::Vector3d> & points);
  // Box centre of cluster c for a track whose box is `size`, seen from `sensor`.
  static Eigen::Vector3d boxCentre(
    const Cluster & c, const Eigen::Vector3d & size, const Eigen::Vector3d & sensor);
  double freeFraction(
    const Cluster & c, const std::vector<Eigen::Vector3d> & points,
    const uav_nav_core::OccupancySnapshot * map) const;
  bool touchesStructure(const Cluster & c, const uav_nav_core::OccupancySnapshot * map) const;
  // What this scan says about the space under cluster c: +1 seen empty, -1 something under
  // it (or too low to fly under), 0 cannot tell (below the lidar's view).
  int emptyBelow(
    const Cluster & c, const std::vector<Eigen::Vector3d> & points,
    const Eigen::Vector3d & sensor) const;
  // The newest map at least map_lag old at t (null if none).
  std::shared_ptr<const uav_nav_core::OccupancySnapshot> laggedMap(double t, double * map_time) const;

  TrackerOptions options_;
  std::vector<Track> tracks_;
  std::vector<Cluster> clusters_;
  std::deque<std::pair<double, std::shared_ptr<const uav_nav_core::OccupancySnapshot>>> maps_;
  uint32_t next_id_{1};
};

}  // namespace uav_perception

#endif  // UAV_PERCEPTION__OBSTACLE_TRACKER_HPP_
