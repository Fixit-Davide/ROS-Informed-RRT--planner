# uav_behavior_server

The recovery behaviours as actions: climb, back up, wait. What Nav2's `behavior_server` is to
its tree, this server is to the [navigator](../uav_navigator/README.md)'s: the tree decides
when, the server does them. Part of [uav_nav](../README.md).

| | |
|-|-|
| In | `voxel_map`, `dynamic_obstacles`, `/controller_server/state` |
| Actions | `climb` (`uav_nav_msgs/Climb`), `back_up` (`BackUp`), `wait` (`Wait`) |
| Uses | the controller's `follow_path` |
| Parameters | `behavior_server:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml) |

It never talks to PX4. Climb and back-up hand their path to the controller's `follow_path`
action, which keeps its block checks and its braking on cancel, so the controller stays the
only node that commands the vehicle. One behaviour runs at a time; each first waits up to
`hover_timeout` (5 s) for the controller to stop and hover.

- **A new request preempts the running behaviour** (as in Nav2): the old one ends with
  `CANCELED` ("preempted by …") and its path is canceled, so the controller brakes before the
  new one starts. The tree gives up on a behaviour after its `timeout` and starts the next
  one at once, before its cancel has arrived; refusing it (`BUSY`, "climb is running") made
  every recovery after it fail in the same tick and aborted the navigation.
- **A blocked path fails the behaviour:** when the controller reports a climb's or back-up's
  path blocked for `blocked_timeout` (3 s) in a row, a moving object holding it, the path is
  canceled and the behaviour fails, so the next recovery starts instead of waiting out the
  tree's 30 s timeout.

## Behaviours

- **Climb:** rise straight up by `height`, through space that is free and, with
  `climb.require_seen` (on), that the lidar has seen, stopping below the first box that is
  not; then hover `dwell_time` so the lidar maps what is now in view (the top of the wall,
  what lies behind it). Fails with `NO_SPACE` below `climb.min_height` (0.3 m) of room. The
  16-channel lidar sees ±15°, so the column right above the drone was only seen from a few
  metres back: the climb stops where that view ended. On success the tree may plan up to
  `bounds.ceiling` (6.5 m) for the rest of that goal.
- **Back up:** fly back up to `distance` along the way the vehicle came. The server records
  the positions flown (every 0.3 m, the last 60 m) and stops before the first part of that
  way that is no longer free.
- **Wait:** hover until no moving object is within `clear_radius`, or `duration` at most.
  Succeeds either way (`cleared` tells which); with nothing moving nearby it ends after half
  a second.

`behaviors.hpp` holds the geometry (climb altitude, way back, trail) without ROS;
`behavior_server.hpp` the node.

## Measured

In `recovery_course`, from the origin to in front of the barrier, behind it and back:

- **With `bounds` narrowed to y = ±8 m** (no route around the barrier at all): planning
  fails, `Wait` ends at once (nothing moving near), `Climb` rises 1.8 m through seen space,
  the next plan flies over the barrier at 5.2 m: 19 s for that leg. On the way back the round
  goes on with `BackUp` (3 m back along the trail, which leads up over the barrier), and the
  goal is reached in 20 s.
- **With the default ±20 m:** the route round the barrier's still unmapped end is a long
  detour, so the planner flies over it directly ("Route over: 9.5 m up to 6.5 m instead of
  32.6 m around"): 11–12 s for the leg over it and 15–17 s back in three runs, against 300 s
  and still exploring along the wall before routes could be raised.

## Health

`behavior_server: behaviors` on `/diagnostics` turns WARN with no controller state, or when
`follow_path` is not available. It reports runs and successes of each behaviour, the trail
length, whether the map has a seen layer, and the last outcome.

## Tests

Climb and back-up geometry (`test_behaviors`), and the node against a fake controller
(`test_behavior_server`: preemption, blocked timeout):

```bash
colcon test --packages-select uav_behavior_server && colcon test-result --verbose
```
