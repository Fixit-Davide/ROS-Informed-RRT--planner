# uav_planners

The default planner plugins of the [planner server](../uav_planner_server/README.md): A\* for
the global route and OMPL's AIT\* (or ABIT\*) for the local path. Part of
[uav_nav](../README.md).

| Plugin | Interface | Parameters |
|-|-|-|
| `uav_planners::AStarPlanner` | `uav_nav_core::GlobalPlanner` | `planner_server.global_planner.*` |
| `uav_planners::OmplLocalPlanner` | `uav_nav_core::LocalPlanner` | `planner_server.local.*`, `planner_server.local_planner.*` |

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
  Informed-RRT\* (the local planner then) spent on every request before.
- **Height costs extra** (`climb_weight` 1.0, `descent_weight` 0.2): a move costs its length
  plus that much per metre up or down, and the heuristic is the same cost of the straight
  line to the goal, so it stays admissible. With 1.0, a metre of climb costs as much as two
  metres level: going around wins unless it is that much longer. In the unit test a low wall
  is flown over with length alone, and around with `climb_weight` 3. Shortcutting never
  raises the cost (it is a norm). With both weights at 0 only the length counts.
- **Unseen space costs extra** (`unseen_weight` 1.0): unseen space is free for the
  planner, so a route used to cut through the unmapped side of a wall as readily as
  through mapped corridors, and was blocked again as soon as that side was seen. A move
  into a node whose robot box is seen to fraction f now costs (1 + `unseen_weight` ·
  (1 − f)) times as much (up to twice with 1.0); the heuristic is unchanged, so it stays
  admissible. Shortcuts are then taken only when their cost, sampled every lattice step
  along them, is not higher than the chain they replace. In the unit test, with only a
  detour seen, the route takes the detour with weight 3 and goes straight with 0. A map
  without a seen layer changes nothing; 0 turns it off. `uav_nav_bringup/config/nav.yaml`
  sets 3.0: on the obstacle course it stopped the drone from circling the maze through
  unseen space (6/6 tours, against 5/6 with 1.0).
- **Keeping off obstacles** (`clearance_weight` 2.0, `clearance_distance` 1 m): by length
  alone a route grazes every wall and pillar it passes, and each voxel newly mapped on that
  face blocks it again. A move into a node whose planning box clears the nearest obstacle by
  c < `clearance_distance` now costs up to (1 + `clearance_weight` · (1 − c / distance)²)
  times as much. The clearance comes from a distance field
  (`uav_nav_core::DistanceField`, an exact distance transform on the lattice's own nodes)
  over the start and goal grown by `clearance_window` (8 m) on each side: over all of
  mixed_field's 104 × 104 m it takes 50–90 ms, around a 20 m route a few. A shortcut must also
  pass no closer to an obstacle than the lattice path it replaces: by cost alone, grazing a
  pillar's corner for a short stretch is cheaper than keeping clear along its whole side. In
  the unit test the route past a pillar keeps 0.52 m off it instead of 0.00 m, 0.37 m
  longer (the 0.4 m lattice rounds the rest). 0 turns it off.

## Local path: AIT\* or ABIT\*

- **Local goal:** the point `local.horizon` (10 m) along the route, or the goal if it is
  closer.
- **Window:** the planner samples only inside that part of the route's bounding box, plus
  `local.window_margin` (2 m) on each side and the full altitude band.
- **Straight lines:** if the straight line from the start to the local goal is free
  (`local.direct_if_visible`), it is the path. The planner would only converge to it, so
  the solve is skipped. On the walls tours that covered 14 of 32 plans.
- **Planner** (`local_planner.planner`): otherwise one of
  [OMPL](https://ompl.kavrakilab.org/)'s informed-tree planners plans within the window, with
  the same climb and descent weights as A\* on top of the length (the length stays an
  admissible heuristic, since the cost is never below it). Both are anytime: they use the
  whole solve time (0.5 s), sample in batches (`batch_size`, 100) and, once they have a path,
  only where a shorter one could be.
  - `ait_star` (AIT\*, the default): a reverse search from the goal over the same samples
    gives every edge an obstacle-aware estimate of the cost to go, so the first path comes
    early even between close walls.
  - `abit_star` (ABIT\*): BIT\*'s batches searched in cost order, with an inflated
    heuristic for a quick first path.

  On the obstacle course (2 runs each) AIT\* flew the tour in 185 and 274 s with 32 and 60
  blocked paths, ABIT\* in 235 and 285 s with 56 and 58, and Informed-RRT\* (the planner
  before) in 174 and 278 s with 32 and 54; the walls corner took 64.5 s (AIT\*) and 63.9 s
  (ABIT\*). Most of the spread is the maze leg, which takes either about 55 s or about 170 s
  whatever the planner (the `main` branch too). AIT\* got fewer local solves for the same
  flight (24 against 39 in the faster run). EIT\*, AIT\*'s successor, needs OMPL 1.7; ROS 2
  Lyrical ships 1.6.
- **Next segment:** when less than the navigator tree's `replan_distance` (5 m) of a segment
  is left, the next one is planned from the segment's end, which lies on the route. The drone
  flies the current segment to its end, the two meet roughly in line, and every join on the
  walls tours kept cruise speed (1.35–1.5 m/s). Only the last segment ends at the goal.
- **Fallback:** if the planner finds no exact path in the window
  (`local.fallback_to_route`, on by default), the drone flies the A\* route up to the local
  goal instead. The route is already collision free for the planning box, so this is safe,
  and it keeps the drone moving in tight spaces such as a maze, where the planner can run out of
  time between close walls.
- **Simplifying** (`local_planner.simplify`): `shortcut` (the default) cuts the tree's path
  every 0.5 m and goes from each point straight to the farthest one the robot box can fly
  to, as A\* does with its route: fewer, straighter legs, so fewer turns to slow down and yaw
  for. A cut must clear obstacles by `shortcut_clearance` (0.3 m) more than the planning
  box; elsewhere the tree's path stays. Cuts that only cleared the planning box grazed the
  walls, and every newly mapped voxel on a wall face blocked them again: in the
  obstacle course's maze that meant 50 blocked paths (172 s) instead of 32 (157 s), with
  Informed-RRT\*. Not with the `balanced` objective, whose detours away from obstacles are
  wanted.
  `bspline` is OMPL's vertex reduction and B-spline smoothing (kept only if collision free),
  which added many small bends; `none` keeps the tree's path.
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
  of an obstacle, and RRT\* then frees a node twice and segfaults. RRT\* (the `balanced`
  objective) therefore uses `NearestNeighborsSqrtApprox`; AIT\* and ABIT\* keep their own.
- **NaN samples:** when an informed planner finds an almost straight path at once, its
  informed ellipsoid collapses and OMPL can sample NaN states. They are rejected before the
  collision check and counted in a warning; the path found is unaffected.
- **Unknown space is free:** A\* routes through space nothing has seen. Raised routes over a
  detour fly over walls (whose top has been seen: `route.over_seen_fraction`) into space the
  lidar has not seen behind them; the controller slows
  down to stop within seen space there, and its path check and the replans handle what
  appears.
