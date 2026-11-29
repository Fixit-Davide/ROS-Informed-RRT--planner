# uav_nav_bringup

Launch files, parameters and the RViz view of the UAV navigation servers, plus the PX4 SITL
model and worlds. The [top-level README](../README.md) explains how the system works, with
[diagrams of how the servers communicate](../README.md#how-the-servers-communicate). This
page is the short reference.

## Build

```bash
source ~/ros2_lyrical/install/setup.bash
cd ~/ros2_ws/src && git clone https://github.com/facontidavide/Bonxai.git   # package bonxai_ros
cd ~/ros2_ws/src && git clone --recursive https://github.com/Auterion/px4-ros2-interface-lib   # px4_ros2_cpp
cd ~/ros2_ws && colcon build --packages-up-to uav_nav_bringup drone_pose
```

Dependencies: `px4_msgs` (must match your PX4 firmware commit, or the topic type hashes
differ and nothing connects), `px4_ros2_cpp` (PX4 ROS 2 Interface Library: the controller's
flight mode; its `main` for PX4 `main`, `release/<version>` for a release), `bonxai_ros` (Bonxai; needs PCL), OMPL, Eigen, `nav2_msgs` and
`nav2_lifecycle_manager`, `nav2_behavior_tree` and `behaviortree_cpp` (navigator tree),
`diagnostic_updater`. Mapping launch: `drone_pose` (`map -> base_link` tf),
`ros_gz_bridge` (SITL only). Visualisation: `rviz2`.

Unit tests:

```bash
colcon build --packages-up-to uav_nav_bringup --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select uav_nav_core uav_perception uav_planners uav_controllers \
  uav_controller_server uav_behavior_server uav_navigator
colcon test-result --verbose
```

## Run

Every terminal: `source ~/ros2_ws/install/setup.bash` and `export RMW_IMPLEMENTATION=rmw_zenoh_cpp`.

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd                         # Zenoh router (PX4 and ROS 2 connect to it)
ros2 launch uav_nav_bringup bringup.launch.py             # real drone: pilot selects "UAV Nav" + arms
```

Simulation (PX4 SITL + Gazebo, `x500_lidar_3d` = PX4's x500 with a 16-channel 3D lidar):

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd
uav_nav_bringup/sim/run_px4_sitl.sh                       # walls world; PX4_GZ_WORLD=obstacle_course|recovery_course, HEADLESS=1, -d under nohup
ros2 launch uav_nav_bringup bringup.launch.py use_sim_time:=true auto_arm:=true gz_bridge:=true rviz:=true
```

`recovery_course` has a person-sized box walking a circle across the way and a barrier wider
than the planning volume that can only be flown over (see the world file). It shows the
perception, the routes raised over a detour and, with `route.raise_on_detour: 0`, the
recoveries.

PX4 parameters: [`config/px4/uav_nav_params.txt`](config/px4/uav_nav_params.txt) holds what
the stack relies on (failsafe actions, battery, geofence, speed limits). On a vehicle copy it
to the SD card as `/etc/extras.txt`; `run_px4_sitl.sh` applies it in SITL (`PX4_PARAMS=""`
for none, `PX4_PARAM_<name>=<value>` to change one). PX4 refuses to arm without a GCS link
while `NAV_DLL_ACT > 0`, so the SITL script sets it to 0 (the file has 2, Return).

### Launch arguments

| Argument | Default | |
|-|-|-|
| `params_file` | `config/nav.yaml` | parameters of every server |
| `use_composition` | `true` | one component container with intra-process comms (zero-copy map); `false`: one process per server |
| `perception` | `true` | run the perception node: the map server maps the scan without moving objects (`/static_points`), the others get the moving objects; `false`: the raw scan is mapped |
| `autostart` | `true` | the lifecycle manager configures and activates the servers |
| `use_sim_time` | `false` | `true` in SITL (the lidar cloud is stamped with sim time) |
| `auto_arm` | `false` | the controller selects its PX4 mode ("UAV Nav", or OFFBOARD) and arms (SITL) |
| `mapping` | `true` | also start `drone_pose` and the `base_link -> lidar_link` tf |
| `gz_bridge` | `false` | bridge the Gazebo lidar cloud and `/clock` |
| `rviz` | `false` | open `config/nav.rviz` |
| `log_level` | `info` | |

### Goals

RViz2 **2D Goal Pose** (`/goal_pose`), **Publish Point** on a map voxel (`/clicked_point`:
the goal is `navigator.clicked_point_offset`, 1 m, above the clicked point), or the Nav2
action, whose z is used:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -8.0, z: 2.0}}}}" --feedback
```

A goal below `bounds.min` z (RViz sends z = 0) is flown at `navigator.default_goal_altitude`
(settable at runtime: `ros2 param set /navigator default_goal_altitude 3.0`). Goals are
clamped into `bounds`, up to `bounds.ceiling` in z: a goal above `bounds.max` z raises the top
of the planning volume to it for that navigation. Cancelling the action stops the drone along
its path and hovers.

## Nodes and interfaces

| Node | Package | In | Out |
|-|-|-|-|
| `map_server` | `uav_map_server` | `/static_points` (`/lidar/points` with `perception:=false`), tf, `dynamic_obstacles` | `voxel_map` (`uav_nav_core::VoxelMap`), `voxel_map_updates` (changes), `~/occupied_voxels`, `~/reset_map`, `~/save_map`, `~/load_map` |
| `perception` | `uav_perception` | `/lidar/points`, tf, `voxel_map` | `/static_points`, `dynamic_obstacles` (`uav_nav_msgs/DynamicObstacleArray`), `~/markers` |
| `planner_server` | `uav_planner_server` + `uav_planners` plugins | `voxel_map`, `dynamic_obstacles` | `compute_path` action, `~/global_path`, `~/local_path`, `~/path_markers` |
| `controller_server` | `uav_controller_server` + `uav_controllers` follower plugin | `voxel_map`, `dynamic_obstacles`, `/fmu/out/vehicle_odometry`, `vehicle_status`, `vehicle_command_ack`, `battery_status`, `vehicle_land_detected`, `vehicle_local_position`, `failsafe_flags` | `/fmu/in/*` setpoints and commands, the "UAV Nav" PX4 mode (helper node `controller_server_px4_mode`), `follow_path` action, `~/get_replan_start`, `~/state`, `~/trajectory` |
| `behavior_server` | `uav_behavior_server` | `voxel_map`, `dynamic_obstacles`, `/controller_server/state` | `climb`, `back_up`, `wait` actions; flies through `follow_path` |
| `navigator` | `uav_navigator` (+ its BT node plugin) | `/goal_pose`, `/clicked_point`, `/controller_server/state` | `navigate_to_pose` action (`nav2_msgs`) |
| `lifecycle_manager_navigation` | `nav2_lifecycle_manager` | | brings the servers up in that order |

Every server also publishes `/diagnostics` once a second (`ros2 topic echo /diagnostics`
or `rqt_runtime_monitor`).

### Changing things without code

- **Flight limits, in flight:** `ros2 param set /controller_server path_follower.max_speed 1.0`
  (also `max_accel`, `max_lateral_accel`, `max_jerk`, `max_yaw_rate`, `tracking_lag_*`).
- **Path follower:** `controller_server.path_follower.plugin` (default
  `uav_controllers::JerkLimitedFollower`).
- **Known area:** `ros2 service call /map_server/save_map uav_nav_msgs/srv/SaveMap "{filename: /tmp/area.bonxai}"`,
  then start with `map_server.map_file: /tmp/area.bonxai` (reset on takeoff goes back to it).
- **Map transport:** `map_source: updates` makes the planner and controller rebuild the map
  from `voxel_map_updates` (set automatically with `use_composition:=false`); record that
  topic, not `voxel_map`, in bags.
- **Navigation logic:** `navigator.bt.xml_file`. The default tree is
  `uav_navigator/behavior_trees/navigate_with_recovery.xml`: when planning fails 3 times it
  waits for moving objects to pass, climbs to look (and plans up to `bounds.ceiling` after
  it), or backs up, in turn (solve time, attempts, `replan_distance`, the recoveries and their
  heights and distances are XML attributes). `navigate_segments.xml` has no recoveries,
  `navigate_segments_wait_and_retry.xml` only hovers and retries. `navigator.bt.groot_port`
  > 0 shows the tree live in Groot2.
- **Moving objects:** `perception.tracker.*` (what counts as moving), `dynamic_obstacles.*`
  under `/**` (prediction time, margin; an empty `topic` turns them off everywhere),
  `controller_server.dodge.*` (rising out of the way of one that comes at the vehicle).
- **Climbing and cost of height:** `behavior_server.climb.require_seen` (climb only through
  space the lidar has seen), `bounds.ceiling`, `global_planner.climb_weight` /
  `local_planner.climb_weight` (and `descent_weight`): what a metre up costs on top of the
  length. `planner_server.route.raise_on_detour` (1.5): a route below `bounds.max` z longer than
  that many times the straight line is also planned up to the ceiling, and the cheaper flown;
  0 turns it off.
- **Map size:** `map_server.forget.radius` (40 m): blocks farther from the vehicle are
  dropped; 0 keeps everything.
- **PX4 interface:** `controller_server.px4.interface`: `external_mode` (default, a PX4 flight
  mode of its own named `px4.mode_name`) or `offboard` (PX4's OFFBOARD mode).
  `controller_server.safety.min_battery_to_fly` (0.3) and `safety.refuse_battery_warning` (1,
  low): no arming below them.
- **Pose timestamps:** `drone_pose`'s `stamp`: `px4` (default) stamps the tf with the time PX4
  measured the pose, `receive` with its arrival.

`voxel_map` is volatile, keep-last-1 on purpose: with transient-local durability rclcpp
converts every message to keep it for late joiners, and the zero-copy path is lost. The map
server republishes every `republish_period` (1 s) when no scan arrives.

PX4 main over Zenoh publishes the `/fmu` names without suffix; the uXRCE-DDS bridge adds a
`_vN` suffix to versioned messages. The controller's `topics.*` default to the right names
for the RMW in use (`rmw_zenoh_cpp` or not).

## Frames

PX4 works in NED. The servers work in `map_frame` (z-up). The controller's
`frame_convention` selects how NED is mapped: `nwu` (default, same as the `drone_pose`
package that publishes `map -> base_link`) or `enu` (REP-103). It must match the
`map -> base_link` tf used to place the lidar scans.
