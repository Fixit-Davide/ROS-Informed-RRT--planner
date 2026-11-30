# uav_controllers

The default path follower plugin of the [controller server](../uav_controller_server/README.md):
a jerk-limited reference with feed-forward. Part of [uav_nav](../README.md).

| Plugin | Interface | Parameters |
|-|-|-|
| `uav_controllers::JerkLimitedFollower` | `uav_nav_core::PathFollower` | `controller_server.path_follower.*` |

| Header | |
|-|-|
| `speed_profile.hpp` | speed limit along the path: corners, braking to the end |
| `jerk_limited_follower.hpp` | the plugin: jerk-limited reference + feed-forward |

## How it flies a path

- **Speed profile:** the path is parameterized by arc length, with a speed limit along it:
  - at most `max_speed` (1.5 m/s);
  - corner speeds from `max_lateral_accel` and the turn angle at each waypoint;
  - a stop at the goal;
  - all of it reachable by braking at `max_accel`.
- **Reference:** every control tick (20 Hz) a reference point advances along the path. Its
  acceleration is limited to `max_accel` (braking up to twice that), and changes by at most
  `max_jerk` (2 m/s³). It tapers off before the speed limit, and braking looks ahead so it
  can ramp in smoothly.
- **Facing the way:** the nose, and with it the front depth camera, faces the direction of
  travel. The yaw turns at up to `max_yaw_rate` (1 rad/s) toward the path direction
  `yaw_lookahead` (0.5 s) ahead, so it turns into a corner before reaching it. The speed
  waits for it: full speed with the yaw within `heading_tolerance` (0.35 rad, 20°) of that
  direction, slowing down (through the jerk limit) to a stop at twice it. A path that starts
  behind the drone is turned toward on the spot before the drone moves. Vertical stretches
  (a climb) leave the yaw as it is. `heading_tolerance: 0` turns the waiting off.
- **What PX4 receives:** a `TrajectorySetpoint` with the reference position, velocity and
  acceleration as feed-forward, plus that yaw.
- **Lag guard:** if the drone falls more than `tracking_lag_soft` (1 m) behind, the
  reference slows down, and it waits at `tracking_lag_max` (2 m).
- **Limits in flight:** every `path_follower.*` parameter can be changed at runtime:

  ```bash
  ros2 param set /controller_server path_follower.max_speed 1.0
  ```

  Values that make no sense (zero or negative limits, `tracking_lag_max` below
  `tracking_lag_soft`) are rejected; accepted ones apply from the next tick, to the path
  being flown too.

In SITL this turned a stop-and-go 10 m leg (speed oscillating between 0.6 and 0.8 m/s,
16.6 s) into one acceleration, a 1.5 m/s cruise and one stop (10.5 s), with under 0.2 m of
tracking error.

## Tests

The speed profile and the follower with its runtime limits, turning toward a path behind it
before moving, and facing the way through a corner:

```bash
colcon test --packages-select uav_controllers && colcon test-result --verbose
```

## Known issues

- **Overshoot and corner clearance:** PX4 briefly overshoots the commanded speed, to about
  1.8–1.9 m/s at 1.5 m/s, when reaching cruise speed or leaving a corner. The tightest SITL
  pass left about 0.17 m between airframe and wall. Lower `path_follower.max_speed` or
  `max_lateral_accel` for more clearance.
