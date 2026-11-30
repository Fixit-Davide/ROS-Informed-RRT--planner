<div id="header" align="center">
  <img src="https://media.giphy.com/media/M9gbBd9nbDrOTu1Mqx/giphy.gif" width="100"/>
</div>

# uav_nav

Autonomous 3D navigation with obstacle avoidance for a PX4 multirotor on ROS 2.

Give it a goal, for example with RViz2's **2D Goal Pose**. The planner:

1. Builds a 3D occupancy map from a lidar as the drone flies, leaving out the objects that
   move (people, vehicles), which it tracks instead.
2. Plans a coarse global route to the goal with A*, and the flyable path along it with
   Informed-RRT*, a few metres at a time, around the mapped obstacles and where the moving
   ones are heading.
3. Flies the path smoothly, as a PX4 flight mode of its own ("UAV Nav") or in OFFBOARD mode.
4. Replans in flight whenever newly mapped obstacles or moving objects block the path.
5. When no plan can be found, recovers: waits for moving objects to pass, climbs to see over
   what blocks the way and plans higher, or backs up along the way it came.

It runs on ROS 2 Lyrical with PX4 main. PX4 is reached through its native Zenoh client and
`rmw_zenoh_cpp`; the uXRCE-DDS bridge also works. The whole stack is tested end to end in PX4
SITL with Gazebo Jetty.

Like [Nav2](https://docs.nav2.org/), it is split into lifecycle servers, each in its own
package, brought up by `nav2_lifecycle_manager`:

| Package | What it holds |
|-|-|
| [`uav_nav_msgs`](uav_nav_msgs/) | the map and moving-object messages, `ComputePath`, `FollowPath`, `Climb`, `BackUp`, `Wait` actions, `GetReplanStart` service |
| [`uav_nav_core`](uav_nav_core/) | Bonxai map (with the space seen), collision checks against it and moving objects, the zero-copy `VoxelMap` type adapter, the planner and path follower plugin interfaces |
| [`uav_map_server`](uav_map_server/) | lidar → 3D occupancy map |
| [`uav_perception`](uav_perception/) | moving objects in the lidar scans: tracked, and removed from what gets mapped |
| [`uav_planner_server`](uav_planner_server/) | `compute_path`: global route + local path, through plugins |
| [`uav_planners`](uav_planners/) | the plugins: A* (global) and Informed-RRT* (local) |
| [`uav_controller_server`](uav_controller_server/) | `follow_path`: PX4 control (its own flight mode or OFFBOARD), PX4 failsafe and health checks, path following through a plugin, blocked-path detection |
| [`uav_controllers`](uav_controllers/) | the path follower plugin: jerk-limited speed profile with feed-forward |
| [`uav_behavior_server`](uav_behavior_server/) | recovery behaviours as actions: climb, back up, wait |
| [`uav_navigator`](uav_navigator/) | `navigate_to_pose` (`nav2_msgs`): a BehaviorTree.CPP tree drives the planner, the controller and the recoveries |
| [`uav_nav_bringup`](uav_nav_bringup/) | launch, parameters, RViz view, PX4 SITL model and worlds |

The bringup [README](uav_nav_bringup/README.md) is the short reference for build commands,
launch arguments and interfaces. This page explains what the system does and how.

## How it works

```mermaid
flowchart LR
    subgraph PX4["PX4 autopilot (SITL or real)"]
        ODO["/fmu/out/vehicle_odometry, vehicle_status<br/>battery, failsafe flags, command acks"]
        IN["/fmu/in/trajectory_setpoint<br/>/fmu/in/vehicle_command<br/>mode registration (px4_ros2)"]
    end
    subgraph C["nav_container (one process, intra-process comms)"]
        PE["perception"]
        MS["map_server"]
        PS["planner_server<br/>A* + Informed-RRT* plugins"]
        CS["controller_server"]
        BS["behavior_server"]
        NV["navigator"]
    end
    LIDAR["3D lidar<br/>/lidar/points"] --> PE
    DEPTH["front depth camera<br/>/depth_camera/points"] --> PE
    PE -- "static_points" --> MS
    PE -- "dynamic_obstacles" --> PS
    PE -- "dynamic_obstacles" --> CS
    ODO --> DP["drone_pose<br/>map → base_link tf"]
    DP -- tf --> MS
    MS -- "voxel_map (zero-copy)" --> PS
    MS -- "voxel_map (zero-copy)" --> CS
    GOAL["/goal_pose, /clicked_point<br/>or navigate_to_pose"] --> NV
    NV -- compute_path --> PS
    NV -- "follow_path,<br/>get_replan_start" --> CS
    NV -- "climb, back_up, wait" --> BS
    BS -- follow_path --> CS
    ODO --> CS
    CS --> IN
    LM["nav2_lifecycle_manager"] -. configure / activate .-> C
```

**[`drone_pose`](https://github.com/Fixit-Davide/PX4-ROS2-Drone-Composable)** (separate repo)
turns PX4's `VehicleOdometry` (NED position, FRD attitude) into the `map → base_link` tf, a
`/vehicle_pose` and a bounded `/vehicle_path` track. A static `base_link → lidar_link` tf
places the sensor. The tf is stamped with the time PX4 measured the pose (`timestamp_sample`),
not the time it arrived, so each lidar scan is placed with the pose of the moment it was
taken. PX4's clock is not ROS's (the native Zenoh bridge passes PX4's boot-time stamps
through), so `drone_pose` estimates the offset from the messages themselves: the smallest
`received − timestamp` over the last 10 s, restarted when PX4 reboots or the simulation
resets. `stamp: receive` goes back to the arrival time.

The six navigation servers are lifecycle components. By default
(`use_composition:=true`) they are loaded into one component container, one executor
thread each, so a planner solve or a map update never delays the setpoint stream to PX4.
`nav2_lifecycle_manager` configures and activates them in order: map, perception, planner,
controller, behavior, navigator. The stages are described below, after how the servers talk
to each other.

### How the servers communicate

**Data routes.** Every arrow is a topic, action or service, labeled with its name and
message. Thick arrows stay inside the container and are zero-copy. Dotted arrows are for
visualization and lifecycle only. The table below gives the full message types.

```mermaid
flowchart TB
    LIDAR["3D lidar<br/>(ros_gz_bridge in SITL)"]
    CLIENT["RViz2 or an<br/>action client"]
    PX4["PX4 autopilot"]
    DP["drone_pose"]

    subgraph C["nav_container: one thread per server, intra-process comms on"]
        PE["perception<br/>moving objects"]
        MS["map_server<br/>Bonxai map"]
        NV["navigator"]
        PS["planner_server<br/>A* + Informed-RRT*"]
        CS["controller_server<br/>offboard + trajectory"]
        BS["behavior_server<br/>recoveries"]
    end

    LM["nav2_lifecycle_manager"]
    RVIZ["RViz2"]

    LIDAR -->|"/lidar/points<br/>PointCloud2"| PE
    DEPTH -->|"/depth_camera/points<br/>PointCloud2"| PE
    PE ==>|"/static_points<br/>PointCloud2"| MS
    PE ==>|"dynamic_obstacles<br/>DynamicObstacleArray"| PS
    PE ==>|"dynamic_obstacles"| CS
    PX4 -->|"vehicle_odometry"| DP
    DP -->|"/tf<br/>map → base_link"| MS
    CLIENT -->|"/goal_pose PoseStamped<br/>navigate_to_pose action"| NV

    MS ==>|"voxel_map<br/>VoxelMap, zero-copy"| PS
    MS ==>|"voxel_map<br/>VoxelMap, zero-copy"| CS
    MS ==>|"voxel_map"| PE
    NV -->|"climb, back_up, wait<br/>actions"| BS
    BS -->|"follow_path"| CS

    NV -->|"compute_path<br/>action"| PS
    NV -->|"follow_path action<br/>get_replan_start srv"| CS
    CS -->|"~/state<br/>ControllerState"| NV
    CS -->|"reset_map srv<br/>on takeoff"| MS

    PX4 -->|"/fmu/out/*<br/>odometry, status"| CS
    CS -->|"/fmu/in/* at 20 Hz<br/>setpoints, commands"| PX4

    LM -.->|"configure, activate"| C
    C -.->|"voxels, route,<br/>path, trajectory"| RVIZ
```

| Exchange | Kind | From → to | Message | Notes |
|-|-|-|-|-|
| `/lidar/points` | topic | lidar → perception | `sensor_msgs/PointCloud2` | sensor-data QoS, held until its tf is known (→ map_server with `perception:=false`) |
| `/depth_camera/points` | topic | depth_image_proc → perception | `sensor_msgs/PointCloud2` | the front depth camera's image as a cloud, in `depth_camera_optical_frame` (→ map_server with `perception:=false`) |
| `/static_points` | topic | perception → map_server | `sensor_msgs/PointCloud2` | the lidar scan and the depth cloud without the points of moving objects; same frame and stamp as each came |
| `dynamic_obstacles` | topic | perception → map, planner, controller, behavior servers | `uav_nav_msgs/DynamicObstacleArray` | every scan; position, velocity, size and recent trail of each moving object |
| `voxel_map` | topic | map_server → planner, controller, behavior, perception | `uav_nav_core::VoxelMap` ⇄ `uav_nav_msgs/VoxelMap` | volatile, keep last 1, when the map changed (else every 1 s); zero-copy in the container |
| `voxel_map_updates` | topic | map_server → outside subscribers | `uav_nav_msgs/VoxelMapUpdate` | voxels added / removed and seen chunks per snapshot, keyframes every 5 s; `map_source: updates` |
| `compute_path` | action | navigator → planner_server | `uav_nav_msgs/ComputePath` | goal: start, goal, solve time; result: path, route, `final` |
| `get_replan_start` | service | navigator → controller_server | `uav_nav_msgs/GetReplanStart` | where the next plan must start; the controller splices there |
| `follow_path` | action | navigator, behavior_server → controller_server | `uav_nav_msgs/FollowPath` | a new goal replaces the old one (`REPLACED`); cancel = brake and hover |
| `climb`, `back_up`, `wait` | actions | navigator → behavior_server | `uav_nav_msgs/Climb`, `BackUp`, `Wait` | recoveries, one at a time; see [Recovery behaviours](#7-recovery-behaviours-behavior_server) |
| `~/state` | topic | controller_server → navigator | `uav_nav_msgs/ControllerState` | transient local, on change and at 2 Hz |
| `/map_server/reset_map` | service | controller_server → map_server | `std_srvs/Empty` | on takeoff |
| `/fmu/in/*`, `/fmu/out/*` | topics | controller_server ⇄ PX4 | `px4_msgs/*` | setpoint stream at `rate_hz` (20 Hz) |
| `navigate_to_pose`, `/goal_pose` | action, topic | client → navigator | `nav2_msgs/NavigateToPose`, `geometry_msgs/PoseStamped` | Nav2's own goal interface |
| `/diagnostics` | topic | every server → monitor | `diagnostic_msgs/DiagnosticArray` | health once a second, see [Health](#9-health-diagnostics) |

**One navigation, step by step.** The goal arrives while the drone hovers. The first
segment ends `local.horizon` along the route, the second is planned before the first ends,
and a newly mapped obstacle forces one replan:

```mermaid
sequenceDiagram
    autonumber
    participant CL as RViz2 / client
    participant NV as navigator
    participant PS as planner_server
    participant CS as controller_server
    participant MS as map_server
    participant PX4

    par every lidar scan
        MS->>PS: voxel_map (VoxelMap, shared snapshot)
        MS->>CS: voxel_map (same object)
    and every 50 ms
        CS->>PX4: OffboardControlMode + TrajectorySetpoint
        PX4-->>CS: VehicleOdometry, VehicleStatus
    end

    CS->>MS: reset_map (Empty), once armed
    CS-->>NV: state = HOVER (ControllerState)
    CL->>NV: NavigateToPose goal (or /goal_pose)

    NV->>CS: GetReplanStart (lookahead, from_end = false)
    CS-->>NV: start = hold point, following = false
    NV->>PS: ComputePath goal (start, goal, solve_time)
    Note over PS: A* route over the volume, then<br/>Informed-RRT* to the point 10 m along it
    PS-->>NV: ComputePath result (path, route, final = false)
    NV->>CS: FollowPath goal (path, final = false)

    loop 10 Hz while flying
        CS-->>NV: FollowPath feedback (distance_remaining, speed, blocked)
        NV-->>CL: NavigateToPose feedback (pose, distance, time)
    end

    Note over NV: distance_remaining < replan_distance (5 m)
    NV->>CS: GetReplanStart (from_end = true)
    CS-->>NV: start = end of the current segment
    NV->>PS: ComputePath goal
    PS-->>NV: path, final = true
    NV->>CS: FollowPath goal (spliced onto the reference)
    CS-->>NV: previous FollowPath goal ends as REPLACED

    opt the new map blocks the path ahead
        CS-->>NV: feedback blocked = true, braking 0.5 m before it
        NV->>CS: GetReplanStart (lookahead = solve time + 0.2 s)
        CS-->>NV: start = where the reference will be
        NV->>PS: ComputePath goal (supersedes any older request)
        PS-->>NV: path
        NV->>CS: FollowPath goal (spliced, no stop)
    end

    CS-->>NV: FollowPath result SUCCEEDED (goal reached)
    NV-->>CL: NavigateToPose result SUCCEEDED
```

If every retry fails, the navigator cancels the `follow_path` goal instead: the controller
stops along the path and hovers, and the default tree runs a recovery (wait, climb or back
up) before planning again; after six recoveries the navigation is aborted.

At start-up `nav2_lifecycle_manager` calls `configure` then `activate` on map_server,
perception, planner_server, controller_server, behavior_server and navigator, in that order. Each server reads its
parameters and creates its publishers in `configure`, and starts its subscriptions, timers and
action servers in `activate`, so nothing moves before every server is ready.


### 1. Mapping (Bonxai, `map_server`)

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
  Before, those rays were dropped altogether.
- **Seen space:** every voxel a ray has reached exists in the Bonxai grid, free or not. The
  snapshots carry that as a second chunk layer, so a behaviour can ask whether a box is free
  *and seen* (`CollisionWorld::isKnownFree`); the climb recovery uses it. Unseen space is
  still free for the planner.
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
  without the moving objects; the perception tracks with the lidar and removes the points
  inside the moving objects' boxes from the depth cloud), and clears each moving object's box and recent trail from the
  map (`dynamic_obstacles.topic`): what was mapped of it before it was recognised as moving.
  Cleared voxels become unseen, not free; the next hit maps them again.
- **Timing:** a scan is held back by a tf message filter until `map → sensor frame` is known
  at its stamp. In SITL, inserting a 16-channel scan takes about 3–4 ms, and the map of the
  walls world takes about 0.3 MB. A 320 × 240 depth image is 77k points, but the rays are
  cast once per end voxel: in `mixed_field` the two sensors together average about 12 ms
  per inserted cloud, 20 clouds a second.
- **Visualization:** the occupied voxels are published as height-coloured cubes on
  `~/occupied_voxels` at `markers.publish_rate_hz` (2 Hz).

**Incremental snapshots.** The servers plan and check against immutable snapshots of the
occupied voxels. A snapshot is made of chunks of 8³ voxels (aligned with Bonxai's leaves),
grouped by 8³ into regions, all held by `shared_ptr`. A new snapshot rebuilds only the chunks
in which a voxel changed state since the previous one and shares every other chunk, so its
cost follows what the last scan changed, not the size of the map; a scan that changes no
voxel's state gives back the same snapshot, and nothing is republished. Box collision
queries test a chunk's bitmask one 8 × 8 layer at a time. On a synthetic flight over a
200 × 200 m pillar field (16 × 900-point scans):

| Occupied voxels | Insert (Bonxai's `ProbabilisticMap`) | Snapshot, incremental | Snapshot, full rebuild |
|-|-|-|-|
| 130 000 | 11.6 ms (7.6 ms) | 0.74 ms | 22 ms |
| 353 000 | 11.6 ms (7.9 ms) | 0.96 ms | 91 ms |
| 687 000 | 11.6 ms (7.9 ms) | 1.19 ms | 195 ms |

Insert costs more than Bonxai's own because the rays to the ground are cast too (they clear
the space below the vehicle, see above; Bonxai's column maps nothing for them), and the
snapshot carries the seen layer: before both, insert took 6.8 ms and a snapshot 0.46 ms at
704 000 voxels.

**Zero-copy map transport.** The map server publishes each new snapshot on `voxel_map` as a
`uav_nav_core::VoxelMap`: a header plus a `shared_ptr` to that snapshot. An `rclcpp::TypeAdapter` ties this C++ type to the
`uav_nav_msgs/VoxelMap` message (resolution + cell coordinates):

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

In SITL, snapshot + publish now takes about 0.2 ms per scan in the container. An outside
subscriber on `voxel_map` still costs a whole conversion per changed snapshot (about 2 ms at
34 000 voxels), which is what `voxel_map_updates` avoids. Measured before the incremental
snapshots:

- **SITL:** the map server reports `2 intra-process / 2 total subscribers`. At about 11 000
  voxels, snapshot + publish takes 2.6 ms per scan in the container, and 4.9 ms with
  `use_composition:=false`, where each subscriber also has to rebuild the snapshot from the
  message.
- **Unit test:** a 200 000-voxel map reaches two subscribers in 0.13 ms, against 17 ms
  (2.4 MB) just to convert it to and from the message.

**Saving and loading.** `~/save_map` (`uav_nav_msgs/SaveMap`) writes the whole probabilistic
map, free space included, as a Bonxai serialized grid; `~/load_map` (`LoadMap`) replaces the
map with one. With `map_file` set, the map server starts from that file and `~/reset_map`
(called on takeoff) goes back to it rather than to an empty map, so a known area does not
have to be mapped again:

```bash
ros2 service call /map_server/save_map uav_nav_msgs/srv/SaveMap "{filename: /tmp/course.bonxai}"
ros2 launch uav_nav_bringup bringup.launch.py ...   # with map_server.map_file: /tmp/course.bonxai
```

The obstacle-course map after one tour saved to 1.6 MB. Flying the same tour again from it,
the drone knew the maze from the start: 4 blocked-path replans instead of 13 (1 instead of 7
in the maze), all four goals reached.

Why Bonxai rather than OctoMap: [docs/bonxai_eval](docs/bonxai_eval/) compares the two on
recorded SITL scans. Bonxai inserts scans 8.8× faster at 0.2 m, and 16.6× faster
at 0.1 m, a resolution at which octomap_server can no longer keep up with a 10 Hz lidar.

### 2. Moving objects (`perception`)

A map built from every lidar point turns a person walking by into a wall of voxels along
their way, and the planner then avoids where they were rather than where they are going. The
perception node (`uav_perception`) sits between the lidar and the map server and splits each
scan in two: the points of moving objects, which it tracks, and the rest, `/static_points`,
which is what the map server maps.

- **Clusters:** the points between `min_z` and `max_z` are grouped by touching 0.25 m cells.
  Clusters larger than 2.5 m across (walls, buildings) are static by construction; clusters
  narrower than 0.15 m are single lidar columns, the strips a wall falls apart into at
  grazing angles. Neither is tracked.
- **Tracks:** the other clusters are matched to the tracks of the previous scans (nearest
  predicted position within 1 m) and followed by an alpha-beta filter on the centre of their
  box. The lidar sees only the faces turned towards it, so the box keeps the largest size seen
  over 2 s and is placed against the face nearest the sensor; its centre then does not slide
  as the view changes (in the unit test, a box walking past the sensor keeps its velocity
  within 0.3 m/s while the faces in view change).
- **Moving or not:** a track is called moving after 4 sightings, once it has 3 votes: each
  scan on which it passes the tests adds one, each on which it fails takes one away. A scan
  passes when the track is faster than 0.3 m/s, has moved 0.5 m, has at least 30 % of its points deep in space
  the map had seen free 2 s earlier (`map_lag`), and touches nothing that map had occupied.
  A solid object never stands where the lidar has seen through, so this tells a person
  walking from the centroid of a crate, a pillar or a wall sliding as the drone flies past.
  A person far off is hit by one or two rings and passes the free-space test on some scans
  only. With votes counted in a row they could walk up to the drone unconfirmed; a static
  surface fails far more often than it passes and stays near 0.
  "Deep" means the voxel and its horizontal neighbours were seen free and the ones above and
  below were not occupied: pose jitter pushes a wall's points a voxel off its face, or just
  above its top, and those must not count.
- **Partial views and jumps:** close to the drone only a person's head may be above the
  lidar's lower edge. A view showing less than half of a track's height keeps the track
  matched (its points are still left out of the map) but does not move its estimate, and the
  velocity changes by `max_accel` (4 m/s²) × dt at most per scan.
- **Out of view:** a moving track is kept for `coast_time` (2 s) after it was last seen, at the
  position its velocity predicts, and for `hidden_coast_time` (8 s) while that position is in
  the blind zone below the lidar's view (`fov_down`, 15°): a person close under the drone.
  The prediction is a straight line and people turn, so the published box grows per side
  by `coast_growth` (0.5) × speed × the time since the object was last fully seen.
- **Unsteady pose:** a scan taken while the sensor turns faster than `steady.max_turn_rate`
  (0.6 rad/s) or climbs faster than `steady.max_vertical_speed` (0.8 m/s) neither adds to nor
  breaks a track's run of votes. Those are the moments the pose, and so where the scan lands
  in the map, is least certain, and when a wall's pieces seemed to slide.

Each scan, the node publishes the moving objects on `dynamic_obstacles`
(`uav_nav_msgs/DynamicObstacleArray`: position, velocity, size, and the box covering where
the object was over the last 2 s), then the static scan. Everyone else uses that topic:

- **map_server** clears each object's box and trail from the map (what was mapped of it
  before it was recognised).
- **planner_server** and **controller_server** add each object to their collision world as
  its box swept along its velocity over `dynamic_obstacles.prediction_time` (2 s), plus
  `margin`: the planner plans around where it is going, the controller's path check brakes
  before it ("blocked by a moving object") and the navigator replans.
- **behavior_server** waits for them to leave (the `Wait` recovery).
- **controller_server** also rises out of the way of one that comes at the vehicle itself
  (the dodge, in section 6).

`~/markers` shows the tracked boxes in RViz (grey) and the moving ones (orange, with their
velocity). `perception:=false` maps the raw scan, as before.

**Measured** in `recovery_course` (a person-sized box circling at 0.9 m/s across the way to
the barrier, three goals there and back), closest approach of the walker's box to the drone's
centre:

| | Closest approach | Walker voxels left in the map | Moving objects tracked |
|-|-|-|-|
| `perception:=false` | 0.40 m | 33 | — |
| first perception build | 0.0–1.1 m over 5 runs | 9–21 | 4–12 per run |
| with the fixes below (partial views, blind-zone coasting, growing boxes, dodge) | 0.88–1.83 m over 3 runs | 5–18 | 2–4 per run |

The controller braked for the walker 2–5 times and rose out of its way 2–4 times per run. On
the static obstacle course the perception reported no moving object at all, over a whole tour.

### 3. Collision checking

Collisions are checked against the latest snapshot, which the servers can use while the map
keeps changing. The drone is modeled as a box, `robot.size`, by default 0.9 × 0.9 × 0.6 m:
the x500 airframe plus a safety margin.

- **States:** a position is free when that box overlaps no occupied voxel. The check looks up
  the voxels under the box, about 2 µs at 0.2 m. On the recorded tour it agrees with FCL's
  box-versus-octree test on 99.97 % of states.
- **Unseen space under an obstacle** is not free: when a column of the box has an occupied
  voxel above it, within 2 m, and every voxel from the box's top up to it is unseen, the box
  is not free. The lidar often maps only the top of a person far off; a path under that band
  would fly through their legs. Once the lidar has seen under it, the space is flyable.
- **Segments:** a segment is free when every sample along it, every
  `collision_check_resolution` (0.1 m), is free.
- **Clearance:** the distance from the box to the nearest occupied voxel, used by the
  `balanced` objective. It searches 8³-voxel blocks with a bounding-box lower bound, about
  8 µs per query.

Two collision worlds share the same snapshot:

- **Planning world** (planner server): the box grown by `robot.planning_margin` (0.15 m per
  side).
- **Checking world** (controller server): the plain box, used to recheck paths that are
  already planned.

A new voxel therefore has to intrude more than the margin into a path's clearance before the
path counts as blocked. Without this hysteresis, every scan near a wall would trigger a
replan, because RRT* paths hug the boundary they are planned with.

Both worlds also hold the moving objects as extra boxes (each object swept along its
velocity, see above, and reaching down to the ground: what the lidar saw of a person far off
is a floating slice, and a planner routed under it): a state is free when the robot box overlaps neither an occupied voxel
nor one of those boxes. `isKnownFree` additionally needs every voxel under the box to have
been seen.

### 4. Path planning: global A* route, local Informed-RRT* path (`planner_server`)

The planner server serves the `compute_path` action (`uav_nav_msgs/ComputePath`) on a worker
thread. The newest request wins: a solve still running for an older one stops early and
is reported as `CANCELED`, so stale paths are never handed out. It plans in the 3D position
space (R³) inside the box `bounds.min`–`bounds.max`, by default 40 × 40 m and 0.5–4 m in
altitude. Yaw is not part of the search: the drone yaws along the path.

Each request has two levels, and each level is a [pluginlib](https://github.com/ros/pluginlib)
plugin of the `uav_nav_core::GlobalPlanner` / `LocalPlanner` interfaces, picked by
`global_planner.plugin` and `local_planner.plugin` like Nav2's planner plugins. The
`uav_planners` package provides the two below.

**Global route (`uav_planners::AStarPlanner`, `global_planner.*`):**

- **Search:** A* over the whole volume on a lattice of robot positions, spaced
  `global_planner.resolution` (0.4 m) apart.
- **Valid nodes:** a node is usable when the planning box fits there.
- **Moves:** each node connects to its 26 neighbours. A diagonal move must not cut a corner:
  every lattice node on the corners of the cube it spans must be free too. This makes the
  move exactly collision free, as long as the step is no larger than the box.
- **Snapping:** a start or goal inside an inflated obstacle is snapped to the nearest free
  node within 1.2 m, counting down twice as far as up or aside (`snap_down_weight`): a goal
  inside a person's box is moved above or beside them, not under.
- **Shortcutting:** the node chain is shortcut by line of sight, so the route is a few
  straight segments.
- **Reuse** (`route_reuse.*`, on by default): a request for the same goal keeps the last
  route as long as it is still usable. The start is joined to the route (straight to its
  next point, or via the closest point, at most `max_deviation` (2 m) away), and every
  segment from there on is checked against the current map, which takes well under a
  millisecond. A* runs again only when the goal changes, the drone left the route, or the
  map blocks it.On the obstacle-course tours it kept the route for
7 of 29 requests, and for 11 of 21 when flying on a saved map, where fewer new obstacles
appear.
- **Cost:** in the walls world, A* takes 2–86 ms (14 ms on average), versus the 1 s that
  Informed-RRT* spent on every request before.
- **Height costs extra** (`climb_weight` 1.0, `descent_weight` 0.2): a move costs its length
  plus that much per metre up or down, and the heuristic is the same cost of the straight
  line to the goal, so it stays admissible. With 1.0, a metre of climb costs as much as two
  metres level: going around wins unless it is that much longer. In the unit test a low wall
  is flown over with length alone, and around with `climb_weight` 3. Shortcutting never
  raises the cost (it is a norm). With both weights at 0 only the length counts, as before.

**Local path (`uav_planners::InformedRRTStar`, `local.*` and `local_planner.*`):**

- **Local goal:** the point `local.horizon` (10 m) along the route, or the goal if it is
  closer.
- **Window:** RRT* samples only inside that part of the route's bounding box, plus
  `local.window_margin` (2 m) on each side and the full altitude band.
- **Straight lines:** if the straight line from the start to the local goal is free
  (`local.direct_if_visible`), it is the path. Informed-RRT* would only converge to it, so
  the solve is skipped. On the walls tours that covered 14 of 32 plans.
- **Planner:** otherwise [OMPL](https://ompl.kavrakilab.org/)'s Informed-RRT* plans within
  the window, with the same climb and descent weights as A* on top of the length (its
  length-based heuristic and informed sampler stay admissible, since the cost is never below
  the length). It's an anytime planner: it uses the whole solve time (0.5 s) budget,
  and once it has a solution it samples only inside the ellipsoid that could still improve
  on it.
- **Next segment:** when less than the navigator tree's `replan_distance` (5 m) of a segment is
  left, the next one is planned from the segment's end, which lies on the route. The drone flies the
  current segment to its end, the two meet roughly in line, and every join on the walls tours
  kept cruise speed (1.35–1.5 m/s). Only the last segment ends at the goal.
- **Fallback:** if Informed-RRT* finds no exact path in the window
  (`local.fallback_to_route`, on by default), the drone flies the A* route up to the local
  goal instead. The route is already collision free for the planning box, so this is safe,
  and it keeps the drone moving in tight spaces such as a maze, where RRT* can run out of
  time between close walls.

`use_global: false` turns the global level off. Informed-RRT* then plans all the way to
the goal over the whole volume, as before.

**The top of the volume can be raised** for one request: `ComputePath.max_altitude`, up to
`bounds.ceiling` (6.5 m). The navigator's tree sets it after a climb recovery (the plans of
that goal may then fly over what blocked them), and for a goal set above `bounds.max` z. A
route cached for one volume is not reused in another. Keep the ceiling below the map
server's `max_z` (8 m) minus the robot box, or the drone flies where nothing is mapped.

**Long detours are flown over** (`route.raise_on_detour`, 1.5): when the route below
`bounds.max` z is longer than 1.5 times the straight line (+ 2 m), the server also plans it up
to `bounds.ceiling` and flies the cheaper of the two, counting the climb cost ("Route over: …
instead of … around"). A* treats unmapped space as free, so in front of a wall wider than
what the lidar has seen it would otherwise explore along it for its end. The raised route is
reused for the rest of the goal like any other, and a request whose start is already above
the volume plans up to the ceiling. 0 keeps every route below `bounds.max` z unless a
recovery or the goal raises it.

**Moving objects:** the planning world includes them (each as its swept box), so routes and
paths go around where they are heading; a request logs "Planning around N moving objects".

Common to both modes:
- **Objective** (`local_planner.objective`):
  - `path_length`: shortest path.
  - `path_length_cost_to_go`: shortest path, with a cost-to-go heuristic. This is the default.
  - `threshold`: stop at the first path shorter than `cost_threshold`.
  - `balanced`: trade length against clearance from obstacles, using plain RRT*.
- **Invalid starts or goals:** a start or goal inside an inflated obstacle, for example when
  the drone hovers close to a wall, is moved to the nearest valid state within 1.2 m.
- **Post-processing:** the solution is shortcut, smoothed with a B-spline (kept only if still
  collision-free), and the server re-samples every local path every `waypoint_spacing` (1 m).
- **Retries:** the navigator's tree retries a failed plan (3 attempts in the default tree),
  each with twice the previous solve time (0.5, 1, then 2 s, at most `max_solve_time`).

Compared with Informed-RRT* to the goal (1 s solves), three SITL walls tours gave:

| | RRT* to the goal | global A* + local RRT* |
|---|---|---|
| Open 10 m legs | 10.5 s (1 s solve before moving) | 10.0 s (straight line, about 15 ms) |
| Legs through the walls | 26.1 s mean, 22.8–33.1 s, up to 42 m flown | 24.5 s mean, 22.7–27.1 s, 26–27 m |
| Time spent in RRT* | 20 s over 20 solves | 9 s over 18 solves |
| Replans because the path was blocked | 8 | 6 |

**Obstacle course.** The `obstacle_course` world (see [Run](#in-simulation-px4-sitl--gazebo))
has a closed maze of 5 m walls, a field of 36 pillars, a wall with a window and a low wall.
A four-goal mission (servers in one container, routes kept below `bounds.max`) reached every
goal:

| Leg | Time, flown |
|---|---|
| Into the maze | 56.7 s, 57 m |
| Through the pillar field | 55.0 s |
| Through the window | 28.4 s |
| Over the low wall | 16.4 s |

The run replanned 12 times on blocked paths, with no failed plan and no route
fallback. The maze leg varies most between runs: A* treats unmapped
space as free, so how far the drone goes round the outside of the closed maze depends on when
its walls get mapped.

![Gazebo and RViz in the pillar field](docs/images/obstacle_course_forest.jpg)
*Pillar field. Left Gazebo, right RViz: A* route in cyan, local Informed-RRT\* path in green,
flown track in orange, mapped obstacles as voxels.*

![Gazebo and RViz in the maze](docs/images/obstacle_course_maze.jpg)
*Inside the maze; the track shows the first detour round the outside.*

### 5. Path following (`controller_server`)

The controller server is the only node that talks to PX4. It serves the `follow_path`
action (`uav_nav_msgs/FollowPath`). A waypoint list fed to PX4 as bare position setpoints
makes the drone surge toward each waypoint and brake at it. Instead, the path is flown as a
trajectory.

How the reference moves along the path is a plugin, the way Nav2's controller server loads
its controllers: `path_follower.plugin` names a `uav_nav_core::PathFollower`. The server
keeps everything measured along the path (where the reference is, where it must stop,
splicing, the block check, the replan start, the feedback). Each tick the plugin moves the
reference and returns the setpoint, so an MPC or a trajectory optimiser can replace the
follower without touching any of that. The default, `uav_controllers::JerkLimitedFollower`:

- **Speed profile:** the path is parameterized by arc length, with a speed limit along it:
  - at most `max_speed` (1.5 m/s);
  - corner speeds from `max_lateral_accel` and the turn angle at each waypoint;
  - a stop at the goal;
  - all of it reachable by braking at `max_accel`.
- **Reference:** every control tick (20 Hz) a reference point advances along the path. Its
  acceleration is limited to `max_accel` (braking up to twice that), and changes by at most
  `max_jerk` (2 m/s³). It tapers off before the speed limit, and braking looks ahead
  so it can ramp in smoothly.
- **What PX4 receives:** a `TrajectorySetpoint` with the reference position, velocity and
  acceleration as feed-forward, plus a yaw that follows the path direction at up to
  `max_yaw_rate`.
- **Lag guard:** if the drone falls more than `tracking_lag_soft` (1 m) behind, the
  reference slows down, and it waits at `tracking_lag_max` (2 m).
- **Limits in flight:** all of these are `path_follower.*` parameters that can be changed at
  runtime, e.g. `ros2 param set /controller_server path_follower.max_speed 1.0`. Values that
  make no sense (zero or negative limits, `tracking_lag_max` below `tracking_lag_soft`) are
  rejected; accepted ones apply from the next tick, to the path being flown too.

In SITL this turned a stop-and-go 10 m leg (speed oscillating between 0.6 and 0.8 m/s,
16.6 s) into one acceleration, a 1.5 m/s cruise and one stop (10.5 s), with under 0.2 m of
tracking error.

- **Splicing:** a new `follow_path` goal replaces the running one without stopping. The new
  path is joined onto the current reference, so position and speed stay continuous.
- **Cancel:** cancelling the goal brakes along the path, then hovers.

### 6. Navigation and replanning in flight (`navigator`)

The navigator turns a goal, from `/goal_pose` (RViz) or the `nav2_msgs/NavigateToPose`
action, into `compute_path` requests and `follow_path` goals, the role Nav2's bt_navigator
plays there, and the same way: it runs a [BehaviorTree.CPP](https://www.behaviortree.dev/)
tree. The navigator itself only puts the goal and the controller state on the tree's
blackboard, ticks the tree at `bt.loop_rate_hz` (20 Hz) while a navigation runs, and reports
the outcome. What happens in between is the tree, read from `bt.xml_file`:

```
Sequence
├── WaitForAirborne                      RUNNING until the controller hovers (after takeoff)
└── RecoveryNode (6)                     on failure: one recovery, then the pipeline again
    ├── PipelineSequence                 ticks both children every cycle once the first succeeded
    │   ├── RetryUntilSuccessful (3)
    │   │   └── PlanSegment              plans when needed, SUCCESS at once when not
    │   └── FollowPath                   flies the newest path; SUCCESS at the goal
    └── RoundRobin                       the next recovery each time (see section 7)
        ├── Wait                         until nothing moves within 4 m, 5 s at most
        ├── Climb                        2 m through free, seen space; plans may go up to 6.5 m
        └── BackUp                       3 m back along the way flown
```

That is the default tree, `navigate_with_recovery.xml`. `navigate_segments.xml` is the same
without the recoveries (the pipeline alone: a failure aborts the navigation).

- **PlanSegment** decides whether a plan is needed on every tick: a new goal, the segment
  being flown reported blocked, or less than `replan_distance` left on a segment that is not
  the last. It asks the controller's `~/get_replan_start` service where the plan must start
  (the hold point when hovering, the end of the current segment for the next segment, or
  the point the reference will have reached when the plan is ready, since it keeps moving
  meanwhile), then the planner for the path. A failure doubles the solve time for the next
  attempt. When 5 blocked-path replans fall within 8 s (`max_blocked_replans`,
  `blocked_window`), every new path is blocked at once, so it fails instead and the
  recoveries take over.
- **FollowPath** sends each new path to the controller as a new `follow_path` goal, which
  the controller splices onto the reference, and passes the controller's feedback
  (`distance_remaining`, `blocked`) back to PlanSegment through the blackboard. Halting it
  cancels the goal: the controller brakes along the path and hovers.
- **The tree is configuration.** Solve time, attempts, `replan_distance`, recoveries and the
  action and service names are attributes in the XML. Nav2's control nodes
  (`PipelineSequence`, `RecoveryNode`, `RateController`, `RoundRobin`) and BehaviorTree.CPP's
  own nodes can be used: `navigate_segments_wait_and_retry.xml`, next to the default tree,
  wraps the pipeline in a `RecoveryNode` that only hovers 3 s and starts again, without the
  behavior server. Nav2's `RoundRobin` needs `wrap_around="true"` here: without it, it
  reports FAILURE when its last child succeeds.
  New node types go in a plugin library listed in `bt.plugin_libs`. With `bt.groot_port`
  set, [Groot2](https://www.behaviortree.dev/groot/) shows the tree running live.

At `block_check_rate_hz` (5 Hz) the controller rechecks the rest of the path against the
newest map and the moving objects' swept boxes. When newly mapped obstacles or a moving
object block it:

- **The drone keeps flying.** It brakes along the path only if the blocked section is within
  reach, stopping `stop_margin` (0.5 m) before it, and reports `blocked` in the feedback.
- **The navigator replans** from just ahead of the reference, with a fresh global route.
- **The new path is spliced on**, as above.

**Dodging.** Braking does not help against an object that comes at the vehicle. When a
moving object's box, swept over `dodge.horizon` (1.5 s), reaches the vehicle where it is told
to be (hovering, or the path reference), the controller lifts the commanded position over it
(box top + half the robot box + `dodge.margin`, 0.3 m), at `dodge.climb_rate` (1 m/s), only
through free space and not above `bounds.ceiling`; once nothing has come at it for
`dodge.hold_time` (1 s) it goes back down at 0.4 m/s. It applies on top of whatever is
commanded, so the path, its checks and the replans carry on underneath ("Moving object
coming at the vehicle: rising N m out of its way").

**Stepping out of the way.** An object too large to be tracked as moving (a turning bar, a
sliding door) is only in the map, and the path check looks ahead. While hovering, the
controller checks its hold point with the robot box grown by `escape.trigger_margin` (0.15 m);
when something is in it, the hold point moves the shortest way out, up or aside, to free space
plus `escape.margin` (0.3 m), within `escape.max_distance` (2 m) ("Something came into the
vehicle's space: moving N m aside out of it").

**Measured** in `mixed_field` (100 m × 100 m, see [Run](#in-simulation-px4-sitl--gazebo)), a
tour of the four corners and back, about 390 m: every goal was reached before and after these
four changes (votes, unseen space, ground-reaching boxes, escape and blocked-replan recovery).
Closest approach, drone centre to the object's surface:

| | before | after |
|-|-|-|
| walker crossing leg 1 | 0.0 m (through the drone) | 0.65–1.9 m over 3 tours |
| turning bars | 0.0 m (through the hovering drone) | 1.1 m and 2.8 m |
| lowest altitude near walkers | 0.5 m (routed under a walker) | not under walkers; one 0.5 m drop left among trees (Known issues) |

A new goal sent mid-flight is handled the same way: the drone keeps flying the old path
until the plan to the new goal is spliced on. When every retry fails, the pipeline fails,
FollowPath is halted (the drone stops along the path and hovers) and a recovery runs.

**Goals have a height.** `navigate_to_pose` and `/goal_pose` use their z; a z below
`bounds.min` (RViz's 2D goal sends 0) takes `default_goal_altitude`, which can be changed at
runtime (`ros2 param set /navigator default_goal_altitude 3.0`). RViz's **Publish Point**
tool on a map voxel (`/clicked_point`) gives a goal `clicked_point_offset` (1 m) above the
point clicked: on top of a crate, above a wall. Goals are clamped into `bounds`, up to
`bounds.ceiling` in z; a goal above `bounds.max` z raises the top of the planning volume to
its height for that navigation.

### 7. Recovery behaviours (`behavior_server`)

What Nav2's `behavior_server` is to its tree, `uav_behavior_server` is to this one: the
recoveries are actions, so the tree decides when, and the server does them. It never talks to
PX4. Climb and back-up hand their path to the controller's `follow_path` action, which keeps
its block checks and its braking on cancel, so the controller stays the only node that
commands the vehicle. One behaviour runs at a time; each first waits up to `hover_timeout`
(5 s) for the controller to stop and hover.

- **Climb** (`climb`, `uav_nav_msgs/Climb`): rise straight up by `height`, through space
  that is free and, with `climb.require_seen` (on), that the lidar has seen, stopping below
  the first box that is not; then hover `dwell_time` so the lidar maps what is now in view
  (the top of the wall, what lies behind it). Fails with `NO_SPACE` below
  `climb.min_height` (0.3 m) of room. The 16-channel lidar sees ±15°, so the column right
  above the drone was only seen from a few metres back: the climb stops where that view
  ended. On success the tree node writes `raise_planning_to` (6.5 m) to the blackboard, and
  the plans of that goal may use the volume up to there.
- **Back up** (`back_up`, `BackUp`): fly back up to `distance` along the way the vehicle
  came. The server records the positions flown (every 0.3 m, the last 60 m) and stops before
  the first part of that way that is no longer free.
- **Wait** (`wait`, `Wait`): hover until no moving object is within `clear_radius`, or
  `duration` at most. Succeeds either way (`cleared` tells which); with nothing moving
  nearby it ends after half a second.

In the tree they are `Climb`, `BackUp` and `Wait` nodes (`uav_navigator_bt_nodes`), each with
`action_name` and `timeout` ports; halting one cancels its action.

**Measured** in `recovery_course`, from the origin to in front of the barrier, behind it and
back:

- **With `bounds` narrowed to y = ±8 m** (no route around the barrier at all): planning fails,
  `Wait` ends at once (nothing moving near), `Climb` rises 1.8 m through seen space, the next
  plan flies over the barrier at 5.2 m: 19 s for that leg. On the way back the round goes on
  with `BackUp` (3 m back along the trail, which leads up over the barrier), and the goal is
  reached in 20 s.
- **With the default ±20 m:** the route round the barrier's still unmapped end is a long
  detour, so the planner flies over it directly ("Route over: 9.5 m up to 6.5 m instead of
  32.6 m around"): 11–12 s for the leg over it and 15–17 s back in three runs, against 300 s
  and still exploring along the wall before routes could be raised.

On the obstacle course the raised routes go over the maze walls and through the pillar field
from above, all four goals reached:

| Leg | Before perception and recoveries | With perception, recoveries and raised routes |
|-|-|-|
| Into the maze | 45.8 s | 45.2 s (over the maze walls) |
| Pillar field | 53.9 s | 33.0 s (over the pillars) |
| Window | 25.0 s | 33.3 s |
| Low wall | 17.0 s | 16.9 s |

With `route.raise_on_detour: 0` the drone stays below `bounds.max` z (4 m) as before, unless
a recovery or the goal raises it.

### 8. Flight state machine (`controller_server`)

```mermaid
stateDiagram-v2
    [*] --> WAIT_FOR_ODOM
    WAIT_FOR_ODOM --> PRE_OFFBOARD: odometry received
    PRE_OFFBOARD --> TAKEOFF: in its mode + armed (pilot, or auto_arm)
    PRE_OFFBOARD --> HOVER: already airborne (land detector)
    TAKEOFF --> HOVER: takeoff altitude reached
    HOVER --> FOLLOW_PATH: follow_path goal
    FOLLOW_PATH --> FOLLOW_PATH: new follow_path goal (spliced)
    FOLLOW_PATH --> HOVER: goal reached / cancelled
    FOLLOW_PATH --> PRE_OFFBOARD: pilot or PX4 failsafe leaves the mode / disarms
    FOLLOW_PATH --> HOVER: no valid position estimate
```

The state is published on `~/state` (`uav_nav_msgs/ControllerState`).

**How it drives PX4** (`px4.interface`):

- **`external_mode`** (default): the controller registers a flight mode of its own, "UAV Nav"
  (`px4.mode_name`), with the [PX4 ROS 2 Interface
  Library](https://github.com/Auterion/px4-ros2-interface-lib). It shows up in QGroundControl
  and on the RC mode switch next to PX4's own modes, and PX4 treats it as one of them: its
  failsafes, its arming checks and its mode requirements (a valid local position) apply.
  The library needs a plain `rclcpp::Node`, so the mode lives on a helper node
  (`controller_server_px4_mode`) spun on a thread of its own; the controller hands it the
  latest setpoint, which it sends at `rate_hz` while PX4 has the mode selected. If PX4 is not
  up yet, registration is retried every few seconds. PX4 infers a takeoff from position
  setpoints only in OFFBOARD, so the mode is registered with a mode executor: armed in the
  mode on the ground, it flies PX4's own Takeoff mode to `takeoff_altitude` above home, then
  hands over to the mode, and the controller holds where the takeoff ended. Armed in the
  mode in the air, it hands over at once.
- **`offboard`**: PX4's OFFBOARD mode. The controller streams `OffboardControlMode` and a
  setpoint at `rate_hz`; PX4 needs more than 2 Hz to accept and keep OFFBOARD, so
  deactivating the controller makes PX4 fail over (`COM_OF_LOSS_T`, `COM_OBL_RC_ACT`).

Either way the setpoint carries position, velocity and acceleration (feed-forward) and yaw.
Messages to PX4 go out with `timestamp` 0, which PX4 replaces with its own clock on arrival.

**Before a goal:**

- With `auto_arm` the controller selects its mode and arms the vehicle itself, which is meant
  for simulation. Otherwise the pilot does both from the RC or ground station.
- **PX4's answers:** every mode change and arm request is checked against PX4's
  `VehicleCommandAck`. A refusal (denied, rejected, failed, or no answer within 1.5 s) is
  logged once with the result ("PX4 refused ARM: DENIED"), shown on `/diagnostics`, and
  doubles the wait before the next try, from 1 s up to 8 s, so a vehicle that cannot arm is
  not sent a command every second.
- **Fit to fly:** the controller does not arm a vehicle whose battery is below
  `safety.min_battery_to_fly` (30 %) or at `safety.refuse_battery_warning` (low) or worse, or
  that has no valid position or velocity estimate (`vehicle_local_position`). In the
  external mode the same reason fails PX4's arming check for the mode, so the pilot cannot
  arm in it either ("UAV Nav: navigation not ready" in QGroundControl).
- Once armed on the ground it asks the map server to reset the map (`/map_server/reset_map`).
  It then climbs to `takeoff_altitude` (2 m): with its own setpoints in OFFBOARD, through
  PX4's Takeoff mode in the external mode. Whether it is already airborne comes from PX4's
  land detector.

**Pilot or PX4 takes over:** if the vehicle leaves the controller's mode or is disarmed, the
path is dropped and the `follow_path` goal aborted: `FAILSAFE` with the reasons from PX4's
`FailsafeFlags` ("PX4 failsafe: battery low") when PX4's failsafe did it, `PILOT_OVERRIDE`
otherwise. The failsafe flags naming the cause can arrive a moment after the mode change, so
the controller waits up to 1 s for them, and reports only flags that were not already set
before the flight (headless SITL always lacks RC and a ground station), with the battery
level. Not every trigger has a flag: PX4's distance-aware return (`COM_LOW_BAT_ACT` 3) fired
in SITL at 28 % with no flag and no battery warning set, and is then reported as "PX4
failsafe, no failsafe flag set (battery at 28 %)". Paths sent while the pilot or PX4 flies
the vehicle are refused with the same code and reason. The navigator then ends
the navigation at once with that reason: no wait, climb or back up runs, since none may
command a vehicle the pilot or PX4 is flying. The controller will not select its mode again
until the vehicle has been disarmed, so it never fights the pilot or the failsafe. What PX4 does then (return, land,
hold) is PX4's configuration; [`config/px4/uav_nav_params.txt`](uav_nav_bringup/config/px4/uav_nav_params.txt)
sets it for this stack.

**Position estimate lost:** a path cannot be flown without a valid position or velocity
estimate. The controller ends it (`VEHICLE_NOT_READY`) and holds, rejects new paths, and
reports ERROR; PX4's own failsafe for it takes over.

**PX4 parameters** ([`uav_nav_bringup/config/px4/uav_nav_params.txt`](uav_nav_bringup/config/px4/uav_nav_params.txt)):
the settings the stack relies on, as `param set-default` lines. On a vehicle copy the file to
the SD card as `/etc/extras.txt`; `run_px4_sitl.sh` applies it in SITL.

| Parameter | Value | Why |
|-|-|-|
| `COM_OF_LOSS_T`, `COM_OBL_RC_ACT` | 1 s, Hold | the OFFBOARD stream stopped: hold rather than return straight home through obstacles |
| `NAV_DLL_ACT` | Return (0 in headless SITL) | ground station lost |
| `COM_LOW_BAT_ACT` | return at critical, land at emergency | the battery failsafe the controller hands over to |
| `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST`, `GF_ACTION` | 40 m, 10 m, Hold | a fence just outside `bounds` and `bounds.ceiling` |
| `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN` | 5, 2, 1.5 m/s | PX4 clips velocity setpoints to them: above the path follower (1.5 m/s) and the dodge (1 m/s up), a cap on a runaway setpoint |

Review the return altitude (`RTL_RETURN_ALT`) and RC-loss behaviour (`COM_RCL_EXCEPT`) for
the site; the file explains both.

**Checked in SITL** (PX4 main, Zenoh, `recovery_course` and `obstacle_course`):

- **Registration and takeoff:** "UAV Nav" registered as nav_state 23. With the compass failed
  (`failure mag off`), PX4 refused ARM (`TEMPORARILY_REJECTED`) and the retries came after
  2, 4 and 8 s; once the compass was back, PX4 accepted, its Takeoff mode climbed to 2 m in
  7 s and handed over to the mode.
- **Flights:** the recovery course (walker, barrier) and the four obstacle-course legs were
  all reached in the mode. Obstacle course: 37.6 / 28.8 / 24.5 / 17.1 s, against
  45.2 / 33.0 / 33.3 / 16.9 s in OFFBOARD before the pose-timestamp change, no false moving
  objects.
- **Battery failsafe** (simulated battery drained to 5 %): PX4 returned and landed. The path
  ended with `FAILSAFE`, the navigation was aborted at once and no recovery started. In
  OFFBOARD the reason was "battery critical (7 %)"; in the external mode PX4's
  distance-aware return came first, at 24–28 %, with no flag to name it.
- **Pilot takeover** (Hold selected mid-leg): the path ended with `PILOT_OVERRIDE` and the
  navigation was aborted. A goal sent meanwhile waits; selecting "UAV Nav" again in the air
  hands over at once and the goal is flown.
- **Pose timestamps:** `drone_pose`'s stamps were on average about 80 ms earlier than the
  arrival times it used before (in SITL mostly the coarse `/clock` steps).

### 9. Health (`/diagnostics`)

Every server publishes its health on `/diagnostics` once a second with
[`diagnostic_updater`](https://github.com/ros/diagnostics), like any ROS 2 driver, so the
standard tools show it: `ros2 topic echo /diagnostics`, `rqt_runtime_monitor`, or a
`diagnostic_aggregator`. The `diagnostics.*` parameters of each server set when a missing
input turns its status to WARN or ERROR.

| Status | WARN / ERROR when | Also reports |
|-|-|-|
| `map_server: map` | no scan inserted for `scan_timeout` (1 s); ERROR if every scan is dropped for want of a transform | scan rate, dropped scans, voxels, seen chunks, memory, insert and publish time, voxels forgotten and cleared under moving objects, intra-process subscribers |
| `planner_server: planner` | no map for `map_timeout` (3 s); the last plan failed | plugins, busy, plans succeeded / failed / superseded, last route and local time |
| `controller_server: controller` | odometry older than `odometry_timeout` (0.5 s): ERROR when airborne; no vehicle status; external mode not registered; PX4 failsafe or no valid position estimate in the air (ERROR); pilot or failsafe took over; not ready to fly (battery, estimator); PX4 refused a command; following a path on a map older than `map_timeout` | state, PX4 interface, mode and its nav_state, armed, battery, landed, failsafe flags, command refusals, last takeover, follower plugin, input ages, position, speed, distance left, blocked |
| `navigator: navigator` | no controller state for `controller_state_timeout` (2 s) | tree file, goal, navigation time, replans, last outcome |
| `perception: perception` | no scan for 1 s; no map yet (nothing can be confirmed moving) | moving objects, tracked clusters, points removed per scan, processing time |
| `behavior_server: behaviors` | no controller state; `follow_path` not available | runs / successes of each behaviour, trail length, whether the map has a seen layer, last outcome |

A server that is configured but not active reports WARN `inactive`.

## Repository layout

```
uav_nav_msgs/                 VoxelMap(Update), DynamicObstacle(Array), ControllerState, ComputePath,
                              FollowPath, Climb, BackUp, Wait, GetReplanStart, Save/LoadMap
uav_nav_core/
├── occupancy_map.hpp         Bonxai lidar map + incremental, chunked snapshots (occupied, seen),
│                             forgetting, clearing, save / load
├── collision_world.hpp       robot box collision and clearance queries on a snapshot + boxes
├── dynamic_obstacles.hpp     moving objects as swept boxes, their subscription
├── voxel_map.hpp             VoxelMap + its rclcpp::TypeAdapter (zero-copy map transport)
├── voxel_map_update.hpp      change stream: VoxelMapAssembler, MapSubscription (full / updates)
├── polyline.hpp              length, point at arc length, truncate, densify
├── arc_length_path.hpp       arc-length path: position, tangent, projection, slices
├── global_planner.hpp        plugin interfaces of the planner server
├── local_planner.hpp
└── path_follower.hpp         plugin interface of the controller server
uav_map_server/               MapServer: lidar -> map -> voxel_map
uav_perception/
├── obstacle_tracker.hpp      clusters, tracks, moving-or-not tests (no ROS)
└── perception_node.hpp       PerceptionNode: /lidar/points -> /static_points + dynamic_obstacles
uav_planners/
├── astar.hpp                 A* route on a lattice of robot positions + shortcutting (no ROS)
├── astar_planner.hpp         ... as a GlobalPlanner plugin
└── informed_rrt_star.hpp     OMPL Informed-RRT* as a LocalPlanner plugin
uav_planner_server/           PlannerServer: compute_path, route + local path through plugins
uav_controller_server/
├── controller_server.hpp     ControllerServer: PX4 control, follow_path, get_replan_start
├── px4_mode.hpp              the "UAV Nav" PX4 flight mode and its takeoff executor (px4_ros2)
├── px4_link.hpp              PX4 command answers and retries, fit-to-fly checks (no ROS)
└── px4_frames.hpp            NED/FRD <-> map frame (NWU or ENU) conversions
uav_controllers/
├── speed_profile.hpp         speed limit along the path: corners, braking to the end
└── jerk_limited_follower.hpp PathFollower plugin: jerk-limited reference + feed-forward
uav_behavior_server/
├── behaviors.hpp             climb altitude, way back, trail (no ROS)
└── behavior_server.hpp       BehaviorServer: climb, back_up, wait actions
uav_navigator/
├── navigator.hpp             Navigator: navigate_to_pose, goals with a height, runs the tree
├── bt_nodes.hpp              tree nodes: WaitForAirborne, PlanSegment, FollowPath, Climb, BackUp, Wait
└── behavior_trees/           navigate_with_recovery.xml (default), navigate_segments.xml,
                              navigate_segments_wait_and_retry.xml
uav_nav_bringup/
├── config/nav.yaml           parameters of every server (commented)
├── config/nav.rviz           RViz2 view: map, cloud, route, trajectory, drone
├── config/px4/uav_nav_params.txt  PX4 parameters the stack relies on (SD card /etc/extras.txt)
├── launch/bringup.launch.py  servers (+ lifecycle manager, mapping, Gazebo bridge, RViz2)
├── launch/mapping.launch.py  drone_pose, sensor frames (robot_state_publisher), depth image -> cloud, ros_gz_bridge
└── sim/
    ├── models/x500_lidar_3d/      PX4 x500 + 16-channel 3D lidar + front depth camera: model.sdf (Gazebo)
    │                              and x500_lidar_3d.urdf.xacro (sensor frames for robot_state_publisher)
    ├── worlds/obstacle_course.sdf maze, pillar field, window wall and low wall
    ├── worlds/recovery_course.sdf a walking box and a barrier to fly over
    ├── worlds/mixed_field.sdf     100 m x 100 m: dense and sparse halves, walkers, turnstiles, sliding doors
    ├── make_mixed_field.py        generates mixed_field.sdf (and the movers' motion, --movers)
    └── run_px4_sitl.sh            starts PX4 SITL with that model and those parameters (walls world by default)
docs/bonxai_eval/             Bonxai vs octomap benchmark, scripts and results
docs/images/                  screenshots used in this README
```

Unit tests (gtest): map and collision checks, the incremental snapshots (same voxels as
Bonxai's `ProbabilisticMap`, shared chunks, exact deltas, box queries, save / load), the
seen layer (against Bonxai's cells, through the change stream), forgetting, clearing a box,
rays to the ground clearing what stood there, unseen space under an obstacle, the way out of
an obstacle, moving-object boxes reaching the ground, the change stream and its
assembler, polylines, the arc-length path and the `VoxelMap` adapter (`uav_nav_core`); the
tracker: a walking box found moving with its velocity, static objects seen from around, wall
pieces pushed off their face or above their top by jitter, walls, coasting, tracks born on a
freshly reset map, a failed scan taking one vote away (`uav_perception`); A* with and without a climb cost and both plugins
loaded through pluginlib (`uav_planners`); the speed profile and the follower plugin with its
runtime limits (`uav_controllers`); PX4 command retries backing off on refusals and missing
answers, and the battery and estimator checks before a flight (`uav_controller_server`);
climb and back-up geometry (`uav_behavior_server`); and
the navigator running its trees against fake planner, controller and behavior servers:
segment chaining, blocked-path replans, retries, cancel, new goals in flight, the
wait-and-retry recovery, the recoveries in turn, a climb raising the planning volume, a
failed recovery handing over, cancel during a recovery, a PX4 failsafe ending the
navigation without recoveries, paths blocked over and over starting a recovery, and goals
with a height (`uav_navigator`). `drone_pose` tests
its PX4 clock-offset estimate (smallest delay, window, clock jumps).

## Requirements

| What | Version used |
|-|-|
| ROS 2 | Lyrical (source build), C++20 |
| PX4 | main (built against the same Gazebo) |
| Gazebo | Jetty (gz-sim 10), the `gz_*_vendor` packages of ROS 2 |
| Middleware | `rmw_zenoh_cpp` + PX4's Zenoh client (or uXRCE-DDS) |
| Libraries | OMPL 1.6, Eigen 3, PCL (for Bonxai's ROS package) |
| ROS packages | [`px4_msgs`](https://github.com/PX4/px4_msgs), [`px4_ros2_cpp`](https://github.com/Auterion/px4-ros2-interface-lib) (PX4 ROS 2 Interface Library, clone into the workspace), [`bonxai_ros`](https://github.com/facontidavide/Bonxai) (clone into the workspace), [`drone_pose`](https://github.com/Fixit-Davide/PX4-ROS2-Drone-Composable), `nav2_msgs`, `nav2_lifecycle_manager`, `nav2_behavior_tree`, `behaviortree_cpp` (4.x), `diagnostic_updater`, `ros_gz_bridge`, `rviz2` |

`px4_msgs` must match the PX4 commit you fly. Zenoh topic names carry the message type hash,
so a different message definition silently fails to connect. `px4_ros2_cpp` checks the
messages it uses against PX4 when it registers the mode; use its `main` with PX4 `main`, or
its `release/<version>` branch with a PX4 release.

## Build

```bash
source ~/ros2_lyrical/install/setup.bash
cd ~/ros2_ws/src && git clone https://github.com/facontidavide/Bonxai.git   # package bonxai_ros
cd ~/ros2_ws/src && git clone --recursive https://github.com/Auterion/px4-ros2-interface-lib   # px4_ros2_cpp
cd ~/ros2_ws && colcon build --packages-up-to uav_nav_bringup drone_pose
```

Unit tests:

```bash
colcon build --packages-up-to uav_nav_bringup --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select uav_nav_core uav_perception uav_planners uav_controllers \
  uav_controller_server uav_behavior_server uav_navigator
colcon test-result --verbose
```

## Run

Every terminal needs `source ~/ros2_ws/install/setup.bash` and
`export RMW_IMPLEMENTATION=rmw_zenoh_cpp`.

### In simulation (PX4 SITL + Gazebo)

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd                     # Zenoh router: PX4 and ROS 2 meet here
uav_nav_bringup/sim/run_px4_sitl.sh                   # PX4 + Gazebo, x500_lidar_3d in the walls world
# or: PX4_GZ_WORLD=obstacle_course (or recovery_course) uav_nav_bringup/sim/run_px4_sitl.sh
ros2 launch uav_nav_bringup bringup.launch.py use_sim_time:=true auto_arm:=true gz_bridge:=true rviz:=true
```

`mixed_field` is 100 m across: it needs a geofence and planning bounds to match (the defaults
are 40 m and ±20 m):

```bash
PX4_GZ_WORLD=mixed_field PX4_PARAM_GF_MAX_HOR_DIST=80 uav_nav_bringup/sim/run_px4_sitl.sh
sed -e 's/\[-20.0, -20.0, 0.5\]/[-52.0, -52.0, 0.5]/' -e 's/\[20.0, 20.0, 4.0\]/[52.0, 52.0, 4.0]/' \
  uav_nav_bringup/config/nav.yaml > /tmp/nav_mixed_field.yaml
ros2 launch uav_nav_bringup bringup.launch.py use_sim_time:=true auto_arm:=true gz_bridge:=true params_file:=/tmp/nav_mixed_field.yaml
```

**What the launcher does:**

- `run_px4_sitl.sh` links the lidar model into PX4 and starts SITL with PX4's Zenoh
  middleware and the stack's PX4 parameters (`config/px4/uav_nav_params.txt`, as
  `PX4_PARAM_<name>` variables; `PX4_PARAMS=""` for none, `PX4_PARAM_<name>=<value>` to
  change one).
- Set `HEADLESS=1` to run without the Gazebo window, or `PX4_GZ_WORLD=<name>` to pick another
  world. The worlds in `uav_nav_bringup/sim/worlds` (`obstacle_course`, `recovery_course`,
  `mixed_field`) are
  linked into PX4, so they can be picked by name.
- Arguments are passed to the `px4` binary. Add `-d` when running it without a terminal (for
  example under `nohup`); otherwise PX4's shell prints its prompt in a loop and fills the log.

**What the launch options do:**

- `gz_bridge:=true` bridges the Gazebo lidar cloud and `/clock` into ROS. The cloud is stamped
  with simulation time, which is why `use_sim_time:=true` is required.
- `auto_arm:=true` lets the controller select its mode, arm and take off by itself.
- `rviz:=true` opens the navigation view.
- `use_composition:=false` runs every server in its own process. The map then travels as
  `uav_nav_msgs/VoxelMapUpdate` changes; useful to debug or restart one server alone.
- `perception:=false` maps the raw lidar scan and leaves out the moving-object tracking.

**Arming without a GCS:** PX4 refuses to arm while `NAV_DLL_ACT > 0` and no ground station is
connected. `run_px4_sitl.sh` therefore sets `NAV_DLL_ACT` 0 in SITL (the parameter file has
2, Return, for real flights); with QGroundControl connected, `PX4_PARAM_NAV_DLL_ACT=2` keeps
it.

### On a real drone

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd
ros2 launch uav_nav_bringup bringup.launch.py
```

Load [`config/px4/uav_nav_params.txt`](uav_nav_bringup/config/px4/uav_nav_params.txt) as the
SD card's `/etc/extras.txt` first. The pilot selects "UAV Nav" (or OFFBOARD with
`px4.interface: offboard`) and arms. Point `topics.cloud` (perception, and the map
server with `perception:=false`) at the real lidar's cloud, and `lidar_frame` and `lidar_z`
of `mapping.launch.py` at its mounting. For the depth camera, point `depth_image` and
`depth_camera_info` at its driver's topics (a RealSense: `/camera/depth/image_rect_raw`,
`/camera/depth/camera_info`) and set `camera_x`, `camera_z`, `camera_pitch` to its mounting;
the image's `frame_id` must be `depth_camera_optical_frame` (or use the driver's own frames
and drop the camera from `sim/models/x500_lidar_3d/x500_lidar_3d.urdf.xacro`).

### Sending goals

In RViz2, use **2D Goal Pose**, publish on `/goal_pose`, or send the Nav2 action, which
also reports progress and can be cancelled:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 0.0, y: -8.0, z: 2.0}, orientation: {w: 1.0}}}"
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -8.0, z: 2.0}}}}" --feedback
```

A goal below `bounds.min` z, such as RViz's z = 0, is flown at the navigator's
`default_goal_altitude`. Goals outside `bounds` are clamped into them, up to `bounds.ceiling`
in z. RViz's **Publish Point** on a map voxel sends a goal 1 m above it (`/clicked_point`).

## Interfaces

| Topic / action / service | Type | Node |
|-|-|-|
| `/lidar/points` | `sensor_msgs/PointCloud2` | in: perception (map_server with `perception:=false`) |
| `/depth_camera/image`, `/depth_camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | in: the front depth camera (32FC1 m or 16UC1 mm) |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | depth_image_proc → perception (map_server with `perception:=false`) |
| `/static_points` | `sensor_msgs/PointCloud2` | perception → map_server: the scans without moving objects |
| `dynamic_obstacles` | `uav_nav_msgs/DynamicObstacleArray` | perception → map, planner, controller, behavior servers |
| `/perception/markers` | `visualization_msgs/MarkerArray` | out: tracked and moving boxes, velocities |
| `voxel_map` | `uav_nav_msgs/VoxelMap` (as `uav_nav_core::VoxelMap` in the container) | map_server → planner_server, controller_server |
| `/map_server/occupied_voxels` | `visualization_msgs/MarkerArray` | out (transient local), map cubes |
| `/map_server/reset_map` | `std_srvs/Empty` | service: clear the map, or back to `map_file` (also done on takeoff) |
| `voxel_map_updates` | `uav_nav_msgs/VoxelMapUpdate` | map_server → outside subscribers: changes + keyframes |
| `/map_server/save_map`, `load_map` | `uav_nav_msgs/SaveMap`, `LoadMap` | services: map to / from a Bonxai file |
| `compute_path` | `uav_nav_msgs/ComputePath` | action: planner_server |
| `/planner_server/global_path` | `nav_msgs/Path` | out (transient local), A* route |
| `/planner_server/local_path`, `path_markers` | `nav_msgs/Path`, `MarkerArray` | out (transient local), last local path |
| `follow_path` | `uav_nav_msgs/FollowPath` | action: controller_server |
| `/controller_server/get_replan_start` | `uav_nav_msgs/GetReplanStart` | service: controller_server |
| `/controller_server/state` | `uav_nav_msgs/ControllerState` | out (transient local) |
| `/controller_server/trajectory` | `nav_msgs/Path` | out (transient local), the spliced path being flown |
| `climb`, `back_up`, `wait` | `uav_nav_msgs/Climb`, `BackUp`, `Wait` | actions: behavior_server |
| `/fmu/out/vehicle_odometry`, `vehicle_status`, `vehicle_command_ack`, `battery_status`, `vehicle_land_detected`, `vehicle_local_position`, `failsafe_flags` | `px4_msgs` | in: controller_server |
| `/fmu/in/trajectory_setpoint`, `vehicle_command` (and `offboard_control_mode` with `px4.interface: offboard`) | `px4_msgs` | out: controller_server |
| `/fmu/in/register_ext_component_request`, `arming_check_reply`, `setpoint_config`, ... | `px4_msgs` | the external mode's registration and arming checks (px4_ros2) |
| `navigate_to_pose` | `nav2_msgs/NavigateToPose` | action: navigator |
| `/goal_pose` | `geometry_msgs/PoseStamped` | in: navigator |
| `/clicked_point` | `geometry_msgs/PointStamped` | in: navigator, a goal `clicked_point_offset` above the point |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out: every server, once a second |

All topic names are parameters (`topics.*`). The PX4 topics default to the right name for
the bridge in use: uXRCE-DDS adds a `_vN` suffix to versioned PX4 messages, PX4's native
Zenoh bridge does not.

## Frames

PX4 works in NED, with an FRD body frame. The servers, the map and RViz use `map_frame`
(z up). The controller's `frame_convention` selects the mapping:

- **`nwu`** (default): x = North, y = West. This is what `drone_pose` publishes.
- **`enu`**: x = East, y = North, as in REP-103.

It must match whatever publishes `map → base_link`, or the map and the drone will not line
up. With `nwu`, RViz shows the scene mirrored compared with Gazebo's ENU world.

## Known issues

- **OMPL 1.6 GNAT bug:** OMPL 1.6's default nearest-neighbor structure,
  `NearestNeighborsGNAT`, returns duplicate tree nodes after a start state has been moved out
  of an obstacle, and RRT* then frees a node twice and segfaults. Both planners therefore use
  `NearestNeighborsSqrtApprox`.
- **Overshoot and corner clearance:** PX4 briefly overshoots the commanded speed, to about
  1.8–1.9 m/s at 1.5 m/s, when reaching cruise speed or leaving a corner. The tightest SITL
  pass left about 0.17 m between airframe and wall. Lower `path_follower.max_speed` or
  `max_lateral_accel` for more clearance.
- **NaN samples on open legs:** when the straight line to the goal is free, Informed-RRT*
  finds an almost optimal path at once, its informed ellipsoid collapses, and OMPL samples
  NaN states for the rest of the solve time. They are rejected before the collision check
  and counted in a warning; the path found is unaffected.
- **Unknown space is free:** only mapped obstacles are avoided. Fly slower than the lidar can
  map ahead. Raised routes over a detour fly over walls into space the lidar has not seen
  behind them; the controller's path check and the replans handle what appears there.
- **Below the lidar:** the 16-channel lidar sees ±15°. In front, the depth camera maps what is
  below that; to the sides and behind, a person closer than about 2 m is below the lidar's
  view; their track coasts on its last velocity while predicted there (8 s at most). A
  person who turns while hidden is where the prediction is not. Fly higher than the people
  around, or with a wider sensor.
- **Moving objects are columns:** their boxes reach the ground, so the drone goes round or
  over a flying object, never under it.
- **A drop among trees:** on one `mixed_field` tour the drone sank to the planning floor
  (0.5 m) for a few seconds among the trees of the dense half, with no moving object near;
  the cause is not known yet.
- **Lifecycle publishers and type adapters:** `rclcpp_lifecycle::LifecyclePublisher` has no
  type-adapted `publish(unique_ptr)`, so the map server publishes `voxel_map` with a plain
  rclcpp publisher and only while active.
