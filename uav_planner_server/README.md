# uav_planner_server

Serves `compute_path`: a coarse global route to the goal, then the flyable local path along
it, each through a plugin. Part of [uav_nav](../README.md); the default plugins (A\* and
AIT\*) are in [uav_planners](../uav_planners/README.md).

![Gazebo and RViz in the pillar field](../docs/images/obstacle_course_forest.jpg)
*Pillar field. Left Gazebo, right RViz: A\* route in cyan, local path (then Informed-RRT\*) in
green, flown track in orange, mapped obstacles as voxels.*

| | |
|-|-|
| In | `voxel_map`, `dynamic_obstacles` |
| Out | `compute_path` action (`uav_nav_msgs/ComputePath`), `~/global_path`, `~/local_path` (`nav_msgs/Path`, transient local), `~/path_markers` |
| Parameters | `planner_server:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml) |

## Requests

The `compute_path` action is served on a worker thread. The newest request wins: a solve
still running for an older one stops early and is reported as `CANCELED`, so stale paths are
never handed out. It plans in the 3D position space (R³) inside the box
`bounds.min`–`bounds.max`, by default 40 × 40 m and 0.5–4 m in altitude. Yaw is not part of
the search: the drone yaws along the path.

Each request has two levels, and each level is a [pluginlib](https://github.com/ros/pluginlib)
plugin of the `uav_nav_core::GlobalPlanner` / `LocalPlanner` interfaces, picked by
`global_planner.plugin` and `local_planner.plugin` like Nav2's planner plugins:

1. **Global route** (`uav_planners::AStarPlanner`): A\* over the whole volume, shortcut to a
   few straight segments, and reused while still free.
2. **Local path** (`uav_planners::OmplLocalPlanner`): to the point `local.horizon` (10 m)
   along the route, the straight line when it is free, otherwise AIT\* (or ABIT\*) within a
   window around the route, with the A\* route as fallback.

`use_global: false` turns the global level off. The local planner then plans all the way to the
goal over the whole volume.

**The top of the volume can be raised** for one request: `ComputePath.max_altitude`, up to
`bounds.ceiling` (6.5 m). The navigator's tree sets it after a climb recovery (the plans of
that goal may then fly over what blocked them), and for a goal set above `bounds.max` z. A
route cached for one volume is not reused in another. Keep the ceiling below the map
server's `max_z` (8 m) minus the robot box, or the drone flies where nothing is mapped.

**Long detours are flown over** (`route.raise_on_detour`, 1.5): when the route below
`bounds.max` z is longer than 1.5 times the straight line (+ 2 m), the server also plans it up
to `bounds.ceiling` and flies the cheaper of the two, counting the climb cost ("Route over: …
instead of … around"). A\* treats unmapped space as free, so in front of a wall wider than
what the lidar has seen it would otherwise explore along it for its end. The raised route is
reused for the rest of the goal like any other, and a request whose start is already above
the volume plans up to the ceiling. 0 keeps every route below `bounds.max` z unless a
recovery or the goal raises it.

**Only over a wall whose top has been seen** (`route.over_seen_fraction`, 0.6): where the
raised part of a route crosses over an obstacle (anything occupied under the robot box down
to `bounds.min` z), at least that fraction of the box must have been seen. The lidar sees a
tall wall's face only up to a height; a route over its unseen top was blocked again with
every scan that mapped the wall higher, and replanned over it again ("Route over" 3 times,
then blocked 4 more times from up there in one wall-end leg). Such a route is not taken ("Not
flying over the wall at [x, y]: its top is not seen up to z m"), and a request whose start is
already above the volume (after a climb) then plans no higher than the vehicle is. 0 turns
it off.

**Moving objects:** the planning world includes them, each where it will be while the vehicle
may be at a point (from the point's distance to the start; see
[uav_nav_core](../uav_nav_core/README.md)), so routes and paths go around where they are
heading, not around every place they pass in the next 2 s; a request logs "Planning around
N moving objects". An object whose box the vehicle is already in at the start (one that
came up to it) is left out of that plan, since every route would start blocked ("No
route"); the safety filter and the dodge deal with it. Logged as "Starting inside N moving
object(s)".

**Common to both levels:**

- **Invalid starts or goals:** a start or goal inside an inflated obstacle, for example when
  the drone hovers close to a wall, is moved to the nearest valid state within 1.2 m.
- **Post-processing:** A\* routes and local paths are shortcut by line of sight
  (`uav_nav_core::shortcut`: from each point straight to the farthest one the robot box can
  fly to; for local paths over the path cut every 0.5 m, so the cuts land between the tree's
  random vertices, and only where they clear obstacles by `shortcut_clearance` more), and every local path is re-sampled every `waypoint_spacing` (1 m).
  First, every local path (the planner's, a straight line or the route fallback) is moved
  off the obstacles it runs along (`keep_clear`, `uav_nav_core::keepClear`): an elastic
  band of points every 0.3 m, each pushed away from the nearest obstacle along the gradient
  of a distance field of the map (by up to `step` 0.1 m per iteration, less the clearer it
  is) while the planning box clears it by less than `distance` (1 m), and pulled towards its
  neighbours' middle (`smoothing` 0.3), for `iterations` (30), only to where the path stays
  free; then the points a straight cut can replace within 5 cm are dropped. A search or a
  straight line runs along a wall at whatever clearance the planning box leaves (0.1 m in
  the unit test); the band moves it to 0.69 m, 0.13 m longer, in 3.5 ms. In a passage
  narrower than that it ends up in the middle. AIT\* with a clearance cost of its own was
  tried first: once it has the straight line, its informed samples cover nearly the whole
  window and it found the way round in 1–2 of 10 solves of 0.5 s. `distance: 0` turns it
  off.
  Before that, its corners become arcs (`smoothing.max_radius` 2 m, halved until the
  planning box can fly them, kept sharp below `min_radius` 0.3 m, sampled every `step`
  0.2 m; `uav_nav_core::roundCorners`): the path follower takes an arc of radius r at
  sqrt(max_lateral_accel · r), 1.22 m/s at 1.5 m, where it slowed to ~0.6–0.7 m/s for a
  sharp 90° corner. 0 turns it off.
- **Retries:** the navigator's tree retries a failed plan (3 attempts in the default tree),
  each with twice the previous solve time (0.5, 1, then 2 s, at most `max_solve_time`).

## Measured

Compared with Informed-RRT\* to the goal (1 s solves), three SITL walls tours gave (the
local planner was Informed-RRT\* then):

| | RRT\* to the goal | global A\* + local RRT\* |
|---|---|---|
| Open 10 m legs | 10.5 s (1 s solve before moving) | 10.0 s (straight line, about 15 ms) |
| Legs through the walls | 26.1 s mean, 22.8–33.1 s, up to 42 m flown | 24.5 s mean, 22.7–27.1 s, 26–27 m |
| Time spent in RRT\* | 20 s over 20 solves | 9 s over 18 solves |
| Replans because the path was blocked | 8 | 6 |

**Obstacle course.** The `obstacle_course` world has a closed maze of 5 m walls, a field of
36 pillars, a wall with a window and a low wall. A four-goal mission reached every goal,
before and after the routes could be raised over a detour:

| Leg | Routes below `bounds.max` z | With perception, recoveries and raised routes |
|---|---|---|
| Into the maze | 45.8 s | 45.2 s (over the maze walls) |
| Through the pillar field | 53.9 s | 33.0 s (over the pillars) |
| Through the window | 25.0 s | 33.3 s |
| Over the low wall | 17.0 s | 16.9 s |

A typical run below `bounds.max` z replanned 12 times on blocked paths, with no failed plan
and no route fallback. The maze leg varies most between runs (45.8–56.7 s): A\* treats
unmapped space as free, so how far the drone goes round the outside of the closed maze
depends on when its walls get mapped. With `route.raise_on_detour: 0` the drone stays below
`bounds.max` z (4 m), unless a recovery or the goal raises it.

![Gazebo and RViz in the maze](../docs/images/obstacle_course_maze.jpg)
*Inside the maze; the track shows the first detour round the outside.*

## Health

`planner_server: planner` on `/diagnostics` turns WARN with no map for `map_timeout` (3 s),
or when the last plan failed. It reports the plugins, whether it is busy, plans succeeded /
failed / superseded, and the last route and local planning time.
