# uav_nav_core

The shared library of [uav_nav](../README.md): the map and its snapshots, collision checks
against them and the moving objects, the zero-copy map type, path geometry, and the plugin
interfaces of the planner and controller servers. Nothing in it is a node.

| Header | What it holds |
|-|-|
| `occupancy_map.hpp` | Bonxai lidar map + incremental, chunked snapshots (occupied, seen), forgetting, clearing, save / load; see [uav_map_server](../uav_map_server/README.md) |
| `collision_world.hpp` | robot box collision and clearance queries on a snapshot + extra boxes, the way out of an obstacle |
| `distance_field.hpp` | distance to the nearest obstacle over a grid (exact distance transform), the planners' clearance penalty, the keep-clear band |
| `dynamic_obstacles.hpp` | moving objects as swept boxes or checked in time, their subscription |
| `voxel_map.hpp` | `VoxelMap` + its `rclcpp::TypeAdapter` (zero-copy map transport) |
| `voxel_map_update.hpp` | change stream: `VoxelMapAssembler`, `MapSubscription` (`full` / `updates`) |
| `polyline.hpp` | length, point at arc length, truncate, densify |
| `arc_length_path.hpp` | arc-length path: position, tangent, projection, slices |
| `global_planner.hpp`, `local_planner.hpp` | plugin interfaces of the [planner server](../uav_planner_server/README.md) |
| `path_follower.hpp` | plugin interface of the [controller server](../uav_controller_server/README.md) |

## Collision checking

Collisions are checked against the latest snapshot, which the servers can use while the map
keeps changing. The drone is modeled as a box, `robot.size`, by default 0.9 × 0.9 × 0.6 m:
the x500 airframe plus a safety margin.

- **States:** a position is free when that box overlaps no occupied voxel. The check looks up
  the voxels under the box, about 2 µs at 0.2 m. On a recorded tour it agrees with FCL's
  box-versus-octree test on 99.97 % of states.
- **Unseen space under an obstacle** is not free: when a column of the box has an occupied
  voxel above it, within 2 m, and every voxel from the box's top up to it is unseen, the box
  is not free. The lidar often maps only the top of a person far off; a path under that band
  would fly through their legs. Once the lidar has seen under it, the space is flyable.
- **Seen fraction** (`seenFraction`): the share of the box's voxels the sensors have seen,
  counted with one popcount per chunk layer. `firstUnseen` walks a path and returns the first
  arc length where it drops below a threshold; the controller keeps its stop point before
  it (see [unseen space](../uav_controller_server/README.md#unseen-space)).
- **Segments:** a segment is free when every sample along it, every
  `collision_check_resolution` (0.1 m), is free.
- **Clearance:** the distance from the box to the nearest occupied voxel, used by the
  `balanced` objective. It searches 8³-voxel blocks with a bounding-box lower bound, about
  8 µs per query.
- **Way out** (`findWayOut`): the shortest move, up or aside, that takes the box out of
  whatever it overlaps; the controller's escape uses it.
- **Over a wall** (`isAboveObstacle`, `firstUnseenOverObstacle`): whether something occupied
  is straight under the box, and the first point of a route above a height that is over an
  obstacle with too little of the box seen: the planner server flies over a wall only where
  it has seen over it.
- **Shortcutting** (`shortcut`): from each point of a polyline straight to the farthest later
  one the box can fly to; A\* routes and local paths both use it.

Two collision worlds share the same snapshot:

- **Planning world** (planner server): the box grown by `robot.planning_margin` (0.15 m per
  side).
- **Checking world** (controller server): the plain box, used to recheck paths that are
  already planned.

A new voxel therefore has to intrude more than the margin into a path's clearance before the
path counts as blocked. Without this hysteresis, every scan near a wall would trigger a
replan, because RRT* paths hug the boundary they are planned with.

Both worlds also hold the moving objects, checked in time (`MovingObjects`,
`dynamic_obstacles.timed`): a point `d` metres along the vehicle's way (along the path from
the reference in the controller, the straight line from the plan's start in the planner) meets
only the box each object sweeps while the vehicle may be there, from
`d / arrival.fast_speed - slack` to `d / arrival.slow_speed + slack` seconds, within
`dynamic_obstacles.prediction_time`. A point the vehicle cannot reach within the prediction
time is not blocked by them; it is checked again as the vehicle comes closer. With
`timed: false` every point meets each box swept over all of the prediction time, which blocked
points the object had left long before the vehicle came, and left the planner no route when
the start was in such a box. The boxes reach down to the ground (what the lidar saw of a
person far off is a floating slice, and a planner routed under it). Only an object the
perception node saw flying, with the space under it empty
([`floating`](../uav_perception/README.md#flying-objects)), keeps its own height, so the drone
may pass under it. A state is free when the robot box overlaps neither an occupied voxel nor
one of those boxes.
`isKnownFree` additionally needs every voxel under the box to have been seen.

## Plugin interfaces

Like Nav2's, the servers load their algorithms with
[pluginlib](https://github.com/ros/pluginlib):

- `uav_nav_core::GlobalPlanner`: a route from start to goal over the whole volume.
- `uav_nav_core::LocalPlanner`: the flyable path along that route, a few metres at a time.
- `uav_nav_core::PathFollower`: moves the reference along the path each control tick and
  returns the setpoint (position, velocity, acceleration, yaw).

The default implementations are in [uav_planners](../uav_planners/README.md) and
[uav_controllers](../uav_controllers/README.md).

## Tests

```bash
colcon test --packages-select uav_nav_core && colcon test-result --verbose
```

Map and collision checks, the incremental snapshots (same voxels as Bonxai's
`ProbabilisticMap`, shared chunks, exact deltas, box queries, save / load), the seen layer
(against Bonxai's cells, through the change stream), forgetting, clearing a box, rays to the
ground clearing what stood there, unseen space under an obstacle, the space under an
obstacle that appears up close becoming unseen (and not under the flicker of a wall face, nor
beyond `unsee_max_range`), the seen fraction of a box and the first unseen part of a path, the
way out of an obstacle, routes over a wall whose top was or was not seen, shortcutting,
moving-object boxes reaching the ground unless floating, the change
stream and its assembler,
polylines, the arc-length path and the `VoxelMap` adapter.

## Known issues

- **Flying objects:** a moving object keeps its own height only once the lidar has seen the
  space under it empty on 3 scans in a row; until then (or seen from too close to tell) its
  box reaches the ground, and the drone goes round or over it.
