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
  - corners slow enough to stay within `corner_deviation` (0.15 m) of the corner point: a
    turn of θ needs an arc of radius `corner_deviation / (1 / cos(θ/2) − 1)`, flown at
    `max_lateral_accel` (0.6 m/s at 90°, 1.35 m/s at 45°, not limited below about 25°). θ is
    the turn over 0.5 m on either side, so a corner the planner cut into small bends counts
    as one. The turn-angle curvature alone barely slowed a sharp corner between long legs
    (1.78 m/s at 90° with 5 m legs). `0` turns it off;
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
- **Speed overshoot** (`px4_position_gain`, off by default): PX4 flies at the velocity it is
  sent plus its position gain (`MPC_XY_P`, 0.95) times the distance to the position it is
  sent. The drone lags while it tilts into an acceleration, falls ~0.15 m behind, and then
  catches up faster than the reference: 1.71 m/s at 1.5 m/s on a straight SITL leg (2 runs).
  With `px4_position_gain: 0.95` the velocity sent along the path is lowered so that the sum
  stays within `max_speed`: 1.66 m/s, with the drone trailing the reference by 0.27 m on
  average (0.5 m at most) along the path. The rest is PX4's own velocity loop: in SITL,
  `MPC_XY_VEL_P_ACC` 3.0 and `MPC_XY_VEL_I_ACC` 0.1 brought it to 1.58–1.61 m/s with the
  same setting, and to 1.61–1.62 m/s without it (1.70–1.73 with PX4's 1.8 and 0.4, 2 runs
  each); `run_px4_sitl.sh` now sets those two in SITL. Leading the setpoint in time made it worse (1.90–2.01 m/s). The overshoot is
  for PX4's tuning on the real vehicle; this setting is there for a vehicle that cannot be
  tuned.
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

The speed profile (corner speeds, a corner cut into small bends) and the follower with its
runtime limits, turning toward a path behind it before moving, and facing the way through a
corner:

```bash
colcon test --packages-select uav_controllers && colcon test-result --verbose
```

## Known issues

- **Overshoot and corner clearance:** PX4 briefly overshoots the commanded speed, to about
  1.8–1.9 m/s at 1.5 m/s, when reaching cruise speed or leaving a corner. Before
  `corner_deviation`, the tightest SITL pass left about 0.17 m between airframe and wall.
  Round the end of a wall in the walls world (3 runs each), the closest pass of the drone's
  centre to the wall was 0.48–0.70 m before and 0.76–0.93 m with it (and the other changes
  of that release: seen space, the space under new obstacles), in the same leg times. Lower `corner_deviation`, `max_speed` or `max_lateral_accel` for more clearance.
