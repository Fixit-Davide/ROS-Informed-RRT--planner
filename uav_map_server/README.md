# uav_map_server

Builds the 3D occupancy map from the lidar and the front depth camera, and hands it to the
other servers as immutable snapshots: zero-copy inside the container, as a stream of
changes outside it. Part of [uav_nav](../README.md).

![Lidar map and the depth camera's cloud](../docs/images/depth_camera_wall.jpg)
*RViz: mapped voxels coloured by height, the lidar rings (red), the depth camera's cloud
(cyan), the A\* route (blue), the local path (green) and the flown track (orange).*

| | |
|-|-|
| In | `/static_points` (the perception's scans without moving objects; `/lidar/points` and `/depth_camera/points` with `perception:=false`), tf, `dynamic_obstacles` |
| Out | `voxel_map` (`uav_nav_core::VoxelMap` ⇄ `uav_nav_msgs/VoxelMap`), `voxel_map_updates` (`uav_nav_msgs/VoxelMapUpdate`), `~/occupied_voxels` (markers) |
| Services | `~/reset_map` (`std_srvs/Empty`, called on takeoff), `~/save_map` (`SaveMap`), `~/load_map` (`LoadMap`) |
| Parameters | `map_server:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml) |

## Mapping

The map server subscribes to the lidar cloud (`topics.cloud`) and inserts every scan into a
probabilistic occupancy map built with [Bonxai](https://github.com/facontidavide/Bonxai), at
`resolution` (0.2 m):

- **Ray casting:** each ray lowers the occupancy of the voxels it crosses and raises it where
  it hits, with the same sensor model as octomap_server (hit 0.7, miss 0.4, clamping
  0.12–0.97). Rays longer than `max_range` (15 m) only clear free space. The update loop is
  Bonxai's `ProbabilisticMap` one (a unit test checks they give the same voxels), run on a
  Bonxai grid by `uav_nav_core::OccupancyMap` itself so it can note which voxels change state.
- **Ground filter:** points outside `min_z`–`max_z` (0.3–8 m) in the map frame are not
  mapped, so the ground is not an obstacle. Their rays still clear the free space up to
  where they leave that band (`clear_to_band`, on): looking down towards the ground marks
  the space below the vehicle free, which is what erases a person who stood there and left.
- **Rays without a return:** a lidar ray into open space (nothing within the lidar's 30 m)
  has no point to cast to, so it used to clear nothing, and flying at 2 m in open space
  little ahead was ever "seen". The map server now recovers those rays from the organized
  lidar cloud (`no_return.*`, lidar topic only): every ray keeps its place, row = channel and
  column = firing, and REP 117 writes +inf for "nothing within range" and −inf for
  "something closer than the minimum range". Gazebo multiplies that range by the ray's
  direction, so the signs of x, y, z tell the two apart; only "too far" rays clear, up to
  `no_return.range` (10 m), and mark that space seen. Directions come from the row, the
  column and the lidar's field of view (`horizontal_fov`, `vertical_fov`, from the model's
  SDF); every scan compares its returns with them and clears nothing when they are more
  than `max_error` (2°) off (warning, and a count on `/diagnostics`). NaN points and
  unorganized clouds clear nothing. On real hardware glass and black surfaces can return
  nothing too: lower `no_return.range` or set it to 0 there.
- **Seen space:** every voxel a ray has reached exists in the Bonxai grid, free or not. The
  snapshots carry that as a second chunk layer, so a behaviour can ask whether a box is free
  *and seen* (`CollisionWorld::isKnownFree`); the climb recovery uses it. Unseen space is
  still free for the planner, except under an obstacle (see
  [collision checking](../uav_nav_core/README.md#collision-checking)).
- **Under a new obstacle:** an obstacle that appears in space seen free before (a sliding
  door closing in front of the drone) is often seen only in part up close: the lidar sees
  its top, not the space below, which keeps its old "free" state, and the planner could
  route under it. When a voxel seen free turns occupied, the free voxels below it, down to
  `unsee_below_new` (2 m), that this scan did not see through become unseen again, so the
  [unseen-space-under-an-obstacle](../uav_nav_core/README.md#collision-checking) rule blocks
  them until the sensors see through. Only for something new up close: the voxel is within
  `unsee_max_range` (5 m) of the sensor and had no occupied horizontal neighbour before (the
  flicker of a wall face seen at a grazing angle does not count; without that test the
  static walls world made 10 000 voxels unseen in one flight). The column ends at an
  occupied voxel or one beside an occupied voxel. `0` turns it off. In SITL it made 2–27 voxels unseen per flight in the static walls world, about 100
  in `mixed_field` (doors, movers).
- **Forgetting:** every `forget.period` (2 s) the blocks of 32³ voxels (6.4 m) lying farther
  than `forget.radius` (40 m) from the vehicle horizontally are dropped, so memory and
  whole-map queries (`clearance()`, keyframes, markers) stay bounded on a long flight. In the
  unit test a wall 40 m away is forgotten and the map's memory shrinks; mapping there again
  works as on a fresh map. Set the radius to 0 to keep everything (also needed for a
  `map_file` larger than it).
- **Two sensors:** the 16-channel lidar sees all around but only ±15° up and down: not the
  ground, nor low objects, close in front. A depth camera at the front (87° × 65°, 0.3–10 m,
  pitched 20° down, RealSense D435-like) covers that space. `mapping.launch.py` turns its
  depth image into a cloud (`depth_image_proc`), and the map server maps it like the lidar
  scan, each with its own sensor origin from the tf (`topics.extra_clouds`). Its rays to the
  ground clear the space in front of the drone too. `depth_camera:=false` turns it off.
- **Moving objects:** the map server maps the perception node's `/static_points` (the scans
  without the moving objects, see [uav_perception](../uav_perception/README.md)), and clears
  each moving object's box and recent trail from the map (`dynamic_obstacles.topic`): what
  was mapped of it before it was recognised as moving. Cleared voxels become unseen, not
  free; the next hit maps them again.
- **Threads:** the scans come through tf message filters (on a `uav_nav_core::TfBuffer`,
  whose lookups cannot throw when a jump back in sim time clears the buffer), which call back from the
  executor's thread or the tf listener's own; one lock keeps the two sensors' scans, the
  clearing of moving objects, forgetting, publishing, the services and the diagnostics from
  touching the map at the same time.
- **Timing:** a scan is held back by a tf message filter until `map → sensor frame` is known
  at its stamp. In SITL, inserting a 16-channel scan takes about 3–4 ms, and the map of the
  walls world takes about 0.3 MB. A 320 × 240 depth image is 77k points, but the rays are
  cast once per end voxel: in `mixed_field` the two sensors together average about 12 ms
  per inserted cloud, 20 clouds a second.
- **Visualization:** the occupied voxels are published as height-coloured cubes on
  `~/occupied_voxels` at `markers.publish_rate_hz` (2 Hz).

## Incremental snapshots

The servers plan and check against immutable snapshots of the occupied voxels
(`uav_nav_core::OccupancyMap`). A snapshot is made of chunks of 8³ voxels (aligned with
Bonxai's leaves), grouped by 8³ into regions, all held by `shared_ptr`. A new snapshot
rebuilds only the chunks in which a voxel changed state since the previous one and shares
every other chunk, so its cost follows what the last scan changed, not the size of the map;
a scan that changes no voxel's state gives back the same snapshot, and nothing is
republished. Box collision queries test a chunk's bitmask one 8 × 8 layer at a time. On a
synthetic flight over a 200 × 200 m pillar field (16 × 900-point scans):

| Occupied voxels | Insert (Bonxai's `ProbabilisticMap`) | Snapshot, incremental | Snapshot, full rebuild |
|-|-|-|-|
| 130 000 | 11.6 ms (7.6 ms) | 0.74 ms | 22 ms |
| 353 000 | 11.6 ms (7.9 ms) | 0.96 ms | 91 ms |
| 687 000 | 11.6 ms (7.9 ms) | 1.19 ms | 195 ms |

Insert costs more than Bonxai's own because the rays to the ground are cast too (they clear
the space below the vehicle, see above; Bonxai's column maps nothing for them), and the
snapshot carries the seen layer: before both, insert took 6.8 ms and a snapshot 0.46 ms at
704 000 voxels.

## Zero-copy map transport

The map server publishes each new snapshot on `voxel_map` as a `uav_nav_core::VoxelMap`: a
header plus a `shared_ptr` to that snapshot. An `rclcpp::TypeAdapter` ties this C++ type to
the `uav_nav_msgs/VoxelMap` message (resolution + cell coordinates):

- **Inside the container**, with intra-process comms on, the planner and controller servers
  receive the published object itself. Nothing is converted, serialized or copied, and since
  the snapshot is immutable no lock is needed either.
- **Outside the container** (`ros2 topic echo`), subscribers get the ROS message. rclcpp
  builds it only when such a subscriber exists, and it holds the whole map.

The topic is volatile on purpose: with transient-local durability rclcpp converts every
message to keep it for late joiners. When the map does not change it is republished every
second (`republish_period`), so a late subscriber still gets one.

**Changes only, for everything outside the container.** The map server also publishes
`voxel_map_updates` (`uav_nav_msgs/VoxelMapUpdate`): the voxels that became occupied and
those that became free with each new snapshot, numbered in sequence, plus the whole map as a
keyframe every `updates.keyframe_period` (5 s), when a new subscriber appears, and after the
map is reset or loaded. `uav_nav_core::VoxelMapAssembler` rebuilds the map from that stream,
sharing unchanged chunks like the map server does; after a lost update it waits for the next
keyframe. The planner and controller take the map from either topic (`map_source`: `full`,
or `updates`, which the launch file sets with `use_composition:=false`), and a recording of
`voxel_map_updates` is a replayable map history at a fraction of the size.

On the obstacle-course tour (34 000 voxels at the end), an outside subscriber received
836 MB on `voxel_map` (348 kB per message) and 19.7 MB on `voxel_map_updates` (8 kB per
message, keyframes included): 42 times less. With `use_composition:=false` nobody subscribes
to `voxel_map` at all, and the planner and controller flew the whole tour on maps rebuilt
from the updates.

In SITL, snapshot + publish takes about 0.2 ms per scan in the container. An outside
subscriber on `voxel_map` still costs a whole conversion per changed snapshot (about 2 ms at
34 000 voxels), which is what `voxel_map_updates` avoids. Measured before the incremental
snapshots:

- **SITL:** the map server reports `2 intra-process / 2 total subscribers`. At about 11 000
  voxels, snapshot + publish takes 2.6 ms per scan in the container, and 4.9 ms with
  `use_composition:=false`, where each subscriber also has to rebuild the snapshot from the
  message.
- **Unit test:** a 200 000-voxel map reaches two subscribers in 0.13 ms, against 17 ms
  (2.4 MB) just to convert it to and from the message.

## Saving and loading

`~/save_map` (`uav_nav_msgs/SaveMap`) writes the whole probabilistic map, free space
included, as a Bonxai serialized grid; `~/load_map` (`LoadMap`) replaces the map with one.
With `map_file` set, the map server starts from that file and `~/reset_map` (called on
takeoff) goes back to it rather than to an empty map, so a known area does not have to be
mapped again:

```bash
ros2 service call /map_server/save_map uav_nav_msgs/srv/SaveMap "{filename: /tmp/course.bonxai}"
ros2 launch uav_nav_bringup bringup.launch.py ...   # with map_server.map_file: /tmp/course.bonxai
```

The obstacle-course map after one tour saved to 1.6 MB. Flying the same tour again from it,
the drone knew the maze from the start: 4 blocked-path replans instead of 13 (1 instead of 7
in the maze), all four goals reached.

## Why Bonxai

[docs/bonxai_eval](../docs/bonxai_eval/) compares Bonxai with OctoMap on recorded SITL
scans. Bonxai inserts scans 8.8× faster at 0.2 m, and 16.6× faster at 0.1 m, a resolution at
which octomap_server can no longer keep up with a 10 Hz lidar.

## Health

`map_server: map` on `/diagnostics` turns WARN when no scan was inserted for `scan_timeout`
(1 s), ERROR when every scan is dropped for want of a transform. It also reports the scan
rate, dropped scans, rays without a return cleared per scan, scans whose lidar geometry did
not match, voxels, seen chunks, memory, insert and publish time, voxels forgotten
and cleared under moving objects, voxels made unseen under new obstacles, and the
intra-process subscribers.

## Known issues

- **Unknown space is free for the planner:** only mapped obstacles are planned around. The
  controller keeps the drone able to stop in seen space
  ([unseen space](../uav_controller_server/README.md#unseen-space)).
- **Lifecycle publishers and type adapters:** `rclcpp_lifecycle::LifecyclePublisher` has no
  type-adapted `publish(unique_ptr)`, so the map server publishes `voxel_map` with a plain
  rclcpp publisher and only while active.

## Tests

Recovering the rays without a return from an organized cloud (Gazebo's encoding, wrong field
of view, unorganized cloud):

```bash
colcon test --packages-select uav_map_server && colcon test-result --verbose
```
