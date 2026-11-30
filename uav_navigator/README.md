# uav_navigator

Turns a goal into a flight: serves Nav2's `navigate_to_pose` and runs a
[BehaviorTree.CPP](https://www.behaviortree.dev/) tree that drives the planner, the
controller and the recoveries, the role Nav2's bt_navigator plays there. Part of
[uav_nav](../README.md).

![Tour of mixed_field](../docs/images/mixed_field_tour.png)
*A tour of the four corners of `mixed_field` and back, about 390 m (magenta), over the
world's layout: trees (green), buildings, walkers (orange), turning bars (red circles),
sliding doors (blue).*

| | |
|-|-|
| In | `/goal_pose` (`geometry_msgs/PoseStamped`), `/clicked_point` (`PointStamped`), `/controller_server/state` |
| Out | `navigate_to_pose` action (`nav2_msgs/NavigateToPose`) |
| Uses | `compute_path` (planner), `follow_path` and `get_replan_start` (controller), `climb`, `back_up`, `wait` (behaviors) |
| Parameters | `navigator:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml) |

## The tree

The navigator itself only puts the goal and the controller state on the tree's blackboard,
ticks the tree at `bt.loop_rate_hz` (20 Hz) while a navigation runs, and reports the
outcome. What happens in between is the tree, read from `bt.xml_file`:

```
Sequence
├── WaitForAirborne                      RUNNING until the controller hovers (after takeoff)
└── RecoveryNode (6)                     on failure: one recovery, then the pipeline again
    ├── PipelineSequence                 ticks both children every cycle once the first succeeded
    │   ├── RetryUntilSuccessful (3)
    │   │   └── PlanSegment              plans when needed, SUCCESS at once when not
    │   └── FollowPath                   flies the newest path; SUCCESS at the goal
    └── RoundRobin                       the next recovery each time
        ├── Wait                         until nothing moves within 4 m, 5 s at most
        ├── Climb                        2 m through free, seen space; plans may go up to 6.5 m
        └── BackUp                       3 m back along the way flown
```

That is the default tree, `behavior_trees/navigate_with_recovery.xml`.
`navigate_segments.xml` is the same without the recoveries (a failure aborts the
navigation); `navigate_segments_wait_and_retry.xml` only hovers 3 s and starts again,
without the behavior server.

- **PlanSegment** decides whether a plan is needed on every tick: a new goal, the segment
  being flown reported blocked, or less than `replan_distance` (5 m) left on a segment that
  is not the last. It asks the controller's `~/get_replan_start` service where the plan must
  start, then the planner for the path. A failure doubles the solve time for the next
  attempt. When 5 blocked-path replans fall within 8 s (`max_blocked_replans`,
  `blocked_window`), every new path is blocked at once, so it fails instead and the
  recoveries take over.
- **FollowPath** sends each new path to the controller as a new `follow_path` goal, which
  the controller splices onto the reference, and passes the controller's feedback
  (`distance_remaining`, `blocked`) back to PlanSegment through the blackboard. Halting it
  cancels the goal: the controller brakes along the path and hovers.
- **Climb, BackUp, Wait** call the [behavior server](../uav_behavior_server/README.md)'s
  actions, each with `action_name` and `timeout` ports; halting one cancels its action. A
  successful climb writes `raise_planning_to` to the blackboard, and the plans of that goal
  may use the volume up to there.
- **The tree is configuration.** Solve time, attempts, `replan_distance`, recoveries and the
  action and service names are attributes in the XML. Nav2's control nodes
  (`PipelineSequence`, `RecoveryNode`, `RateController`, `RoundRobin`) and BehaviorTree.CPP's
  own nodes can be used. Nav2's `RoundRobin` needs `wrap_around="true"` here: without it, it
  reports FAILURE when its last child succeeds. New node types go in a plugin library listed
  in `bt.plugin_libs`. With `bt.groot_port` set, [Groot2](https://www.behaviortree.dev/groot/)
  shows the tree running live.

A new goal sent mid-flight is handled the same way: the drone keeps flying the old path
until the plan to the new goal is spliced on. When every retry fails, the pipeline fails,
FollowPath is halted (the drone stops along the path and hovers) and a recovery runs; after
six recoveries the navigation is aborted. A PX4 failsafe or a pilot takeover ends the
navigation at once, without recoveries.

## Goals

`navigate_to_pose` and `/goal_pose` use their z; a z below `bounds.min` (RViz's 2D goal sends
0) takes `default_goal_altitude`, which can be changed at runtime
(`ros2 param set /navigator default_goal_altitude 3.0`). RViz's **Publish Point** tool on a
map voxel (`/clicked_point`) gives a goal `clicked_point_offset` (1 m) above the point
clicked: on top of a crate, above a wall. Goals are clamped into `bounds`, up to
`bounds.ceiling` in z; a goal above `bounds.max` z raises the top of the planning volume to
its height for that navigation.

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: -8.0, z: 2.0}}}}" --feedback
```

## Measured

In `mixed_field` (100 m × 100 m, dense and sparse halves, walkers, a flying ball, turning
bars and sliding doors), the tour above reached every goal. Closest approach, drone centre to
the object's surface, before and after vote decay in the tracker, unseen space under
obstacles, ground-reaching boxes, the controller's escape and the blocked-replan recovery:

| | before | after |
|-|-|-|
| walker crossing leg 1 | 0.0 m (through the drone) | 0.65–1.9 m over 3 tours |
| turning bars | 0.0 m (through the hovering drone) | 1.1 m and 2.8 m |
| lowest altitude near walkers | 0.5 m (routed under a walker) | not under walkers |

## Health

`navigator: navigator` on `/diagnostics` turns WARN with no controller state for
`controller_state_timeout` (2 s). It reports the tree file, goal, navigation time, replans
and the last outcome.

## Tests

The navigator runs its trees against fake planner, controller and behavior servers: segment
chaining, blocked-path replans, retries, cancel, new goals in flight, the wait-and-retry
recovery, the recoveries in turn, a climb raising the planning volume, a failed recovery
handing over, cancel during a recovery, a PX4 failsafe ending the navigation without
recoveries, paths blocked over and over starting a recovery, and goals with a height.

```bash
colcon test --packages-select uav_navigator && colcon test-result --verbose
```

The tests use the ROS graph: stop any running simulation first, or they share its Zenoh
router.
