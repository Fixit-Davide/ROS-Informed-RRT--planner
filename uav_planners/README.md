# uav_planners

The default planner plugins of the [planner server](../uav_planner_server/README.md): A\* for
the global route and OMPL's Informed-RRT\* for the local path. Part of
[uav_nav](../README.md).

| Plugin | Interface | Parameters |
|-|-|-|
| `uav_planners::AStarPlanner` | `uav_nav_core::GlobalPlanner` | `planner_server.global_planner.*` |
| `uav_planners::InformedRRTStar` | `uav_nav_core::LocalPlanner` | `planner_server.local.*`, `planner_server.local_planner.*` |

`astar.hpp` (the search itself) has no ROS dependency; `astar_planner.hpp` wraps it as a
plugin.

## Global route: A\*

- **Search:** A\* over the whole volume on a lattice of robot positions, spaced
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
  millisecond. A\* runs again only when the goal changes, the drone left the route, or the
  map blocks it. On the obstacle-course tours it kept the route for 7 of 29 requests, and
  for 11 of 21 when flying on a saved map, where fewer new obstacles appear.
- **Cost:** in the walls world, A\* takes 2–86 ms (14 ms on average), versus the 1 s that
  Informed-RRT\* spent on every request before.
- **Height costs extra** (`climb_weight` 1.0, `descent_weight` 0.2): a move costs its length
  plus that much per metre up or down, and the heuristic is the same cost of the straight
  line to the goal, so it stays admissible. With 1.0, a metre of climb costs as much as two
  metres level: going around wins unless it is that much longer. In the unit test a low wall
  is flown over with length alone, and around with `climb_weight` 3. Shortcutting never
  raises the cost (it is a norm). With both weights at 0 only the length counts.

## Local path: Informed-RRT\*

- **Local goal:** the point `local.horizon` (10 m) along the route, or the goal if it is
  closer.
- **Window:** RRT\* samples only inside that part of the route's bounding box, plus
  `local.window_margin` (2 m) on each side and the full altitude band.
- **Straight lines:** if the straight line from the start to the local goal is free
  (`local.direct_if_visible`), it is the path. Informed-RRT\* would only converge to it, so
  the solve is skipped. On the walls tours that covered 14 of 32 plans.
- **Planner:** otherwise [OMPL](https://ompl.kavrakilab.org/)'s Informed-RRT\* plans within
  the window, with the same climb and descent weights as A\* on top of the length (its
  length-based heuristic and informed sampler stay admissible, since the cost is never below
  the length). It's an anytime planner: it uses the whole solve time (0.5 s), and once it
  has a solution it samples only inside the ellipsoid that could still improve on it.
- **Next segment:** when less than the navigator tree's `replan_distance` (5 m) of a segment
  is left, the next one is planned from the segment's end, which lies on the route. The drone
  flies the current segment to its end, the two meet roughly in line, and every join on the
  walls tours kept cruise speed (1.35–1.5 m/s). Only the last segment ends at the goal.
- **Fallback:** if Informed-RRT\* finds no exact path in the window
  (`local.fallback_to_route`, on by default), the drone flies the A\* route up to the local
  goal instead. The route is already collision free for the planning box, so this is safe,
  and it keeps the drone moving in tight spaces such as a maze, where RRT\* can run out of
  time between close walls.
- **Objective** (`local_planner.objective`):
  - `path_length`: shortest path.
  - `path_length_cost_to_go`: shortest path, with a cost-to-go heuristic. This is the default.
  - `threshold`: stop at the first path shorter than `cost_threshold`.
  - `balanced`: trade length against clearance from obstacles, using plain RRT\*.

## Tests

A\* with and without a climb cost, and both plugins loaded through pluginlib:

```bash
colcon test --packages-select uav_planners && colcon test-result --verbose
```

## Known issues

- **OMPL 1.6 GNAT bug:** OMPL 1.6's default nearest-neighbor structure,
  `NearestNeighborsGNAT`, returns duplicate tree nodes after a start state has been moved out
  of an obstacle, and RRT\* then frees a node twice and segfaults. Both planners therefore use
  `NearestNeighborsSqrtApprox`.
- **NaN samples on open legs:** when the straight line to the goal is free, Informed-RRT\*
  finds an almost optimal path at once, its informed ellipsoid collapses, and OMPL samples
  NaN states for the rest of the solve time. They are rejected before the collision check
  and counted in a warning; the path found is unaffected.
- **Unknown space is free:** A\* routes through space nothing has seen. Raised routes over a
  detour fly over walls into space the lidar has not seen behind them; the controller slows
  down to stop within seen space there, and its path check and the replans handle what
  appears.
