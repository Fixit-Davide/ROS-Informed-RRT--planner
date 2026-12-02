# uav_controllers

The path follower plugins of the [controller server](../uav_controller_server/README.md): a
jerk-limited reference with feed-forward (the default), and the same reference smoothed in 3D
by a model predictive controller. Part of [uav_nav](../README.md).

| Plugin | Interface | Parameters |
|-|-|-|
| `uav_controllers::JerkLimitedFollower` | `uav_nav_core::PathFollower` | `controller_server.path_follower.*` |
| `uav_controllers::MpcFollower` (needs [CasADi](#mpc-follower)) | `uav_nav_core::PathFollower` | the above and `controller_server.path_follower.mpc.*` |

Pick one with `controller_server.path_follower.plugin`.

| Header | |
|-|-|
| `speed_profile.hpp` | speed limit along the path: corners, braking to the end |
| `jerk_limited_follower.hpp` | the plugin: jerk-limited reference + feed-forward |
| `point_mass_mpc.hpp` | point-mass MPC built with CasADi, solved by qpOASES |
| `mpc_follower.hpp` | the plugin: the jerk-limited reference tracked by that MPC |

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
  - the server's caps per waypoint, if it sends any (`setSpeedCaps`: the controller
    server's `clearance_speed`, slower close to obstacles), held along each segment at the
    lower of its two ends;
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

## MPC follower

`MpcFollower` keeps the jerk-limited follower's reference: the speed profile, the stop point,
the heading and the lag guard all work as above, and so do the controller server's splicing
and block checks. What PX4 receives changes. Each tick:

1. The reference's motion over the next `mpc.horizon_steps` x `mpc.step` (20 x 0.1 s = 2 s)
   is rolled out.
2. A model predictive controller plans the motion of a point mass that tracks it, solved
   as a quadratic program. The jerk is the input and drives the acceleration commanded; the
   vehicle's acceleration follows it after PX4's dead time (`mpc.dead_time`) with a
   first-order lag (`mpc.accel_lag`), and integrates into velocity and position. The plan
   starts `dead_time` ahead: where the vehicle will be once the accelerations already sent
   have reached it. The limits:
   - speed within `max_speed` (horizontal and vertical);
   - the thrust the vehicle needs per unit mass, f = commanded acceleration + rotor drag
     (`drag` x horizontal velocity) + gravity, tilted at most `mpc.max_tilt` (0.35 rad)
     from vertical, its size within `mpc.max_thrust_ratio` (0.8) of the most the rotors give
     and its vertical part above `mpc.min_thrust_ratio` (0.4) of it;
   - jerk within `mpc.max_jerk` (4 m/s^3) per axis;
   - the position within `mpc.max_deviation` (0.15 m, the planner's `planning_margin`) of
     the reference.
   The state limits are soft (heavily penalised slacks), so the problem always has a
   solution. Norms are polygons: 16 sides for the horizontal speed (at most 2 % over the
   limit), 8 for the tilt cone and the deviation (at most 8 %), 17 planes over the tilt cone
   for the thrust (a few %).
3. The first jerk is applied for the tick. PX4 gets the position and velocity the vehicle
   will have at the end of the tick (from the plan as it was `dead_time` ago: the motion
   already committed to), the acceleration the plan has `dead_time` ahead (to command now,
   so that it arrives then; also ahead of the motion by the lag) plus the rotor drag at that
   velocity, and the reference's yaw.

**The vehicle's numbers** (`vehicle.*`) are those of its Gazebo model: mass, number of
rotors, `motor_constant` (rotor thrust = k omega^2), `max_rotor_speed` and
`rotor_drag_coefficient` (drag = c_d omega v, per rotor). For the simulated x500 with our
lidar and camera:

| | value | from |
|-|-|-|
| mass | 2.184 kg | x500_base 2.0 + 4 rotors x 0.016 + lidar 0.05 + camera 0.07 |
| most thrust | 34.2 N | 4 x 8.549e-6 x 1000^2 |
| hover | 0.63 of it, 792 rad/s | sqrt(m g / 4k) |
| thrust range used | 6.3-12.5 m/s^2 | 0.4-0.8: 3.5 m/s^2 down, 2.7 up at most |
| rotor drag | 0.117 1/s | 4 c_d omega_hover / m: 0.18 m/s^2 at 1.5 m/s |

The limits are then the motors': a climb leaves less thrust to tilt with, and descending
leaves more tilt room than a fixed horizontal limit would. The drag feed-forward is what
PX4's velocity integrator otherwise has to build up at every change of speed (and its gain
is low in SITL, 0.1, to stop overshoot). On another airframe, set its own values: mass
weighed, `motor_constant` from a thrust stand (or from the hover throttle), the drag from a
flight at constant speed.

**What it adds:** the jerk-limited reference changes direction at a waypoint from one tick
to the next, with only the acceleration along the path as feed-forward. The MPC sees the
corner coming, starts turning before it within `max_deviation`, and sends the acceleration
toward the inside of the turn as feed-forward. On a 90 deg corner (unit test, 20 Hz): the
velocity sent changes by at most 0.05 m/s per tick instead of 0.41, with 0.27 m/s^2 of
lateral acceleration, a corner cut of 0.03 m, and the same arrival time. PX4 still closes
every loop (position, velocity, attitude): this is the stage before an MPC that commands
attitude and thrust itself.

**In SITL** (walls world, goals (0, -8), (10, -4), (0, 0) at 2 m, 2 tours per follower, the
new SITL velocity gains):

| | MpcFollower | JerkLimitedFollower |
|-|-|-|
| top speed per leg (cruise 1.5 m/s) | 1.54-1.65 m/s | 1.61-1.78 m/s |
| closest pass of the drone to a wall | 0.78-1.03 m | 0.65-0.92 m |
| tour time | 65.8, 66.5 s | 72.7 (one leg replanned), 66.7 s |
| solver failures | 0 | - |

The overshoot on leaving a corner (1.77-1.78 m/s with the jerk-limited reference) is mostly
gone, and the drone keeps more room from the walls in the corners. Two tours each: the
spread between runs is of the same order as some of these differences.

**PX4's delay** (`mpc.dead_time` 0.2 s and `mpc.accel_lag` 0.05 s in `nav.yaml`) was
fitted on SITL tours: the acceleration the drone had (its odometry velocity,
differentiated) against the acceleration it was sent, less the drag feed-forward. On five
tours a dead time of 0.17-0.26 s followed by a lag of 0.01-0.07 s fits best (rms error
0.07-0.17 m/s^2 on the three tours flown with the lag model below, 0.30-0.35 on the two
before it). A first-order lag alone (0.15-0.18 s) fits worse (0.34-0.39 on those two, 0.41-0.49
with no lag): it was the model of the table below, `accel_lag` 0.17 s with no dead time.

**Thrust, drag and lag in SITL** (same tours as above, with the SITL velocity gains). The
MPC before this model, the model without the lag, and the full model:

| | before | thrust + drag, lag 0 | thrust + drag + lag 0.17 s |
|-|-|-|-|
| top speed per tour (cruise 1.5 m/s) | 1.77, 1.80 | 2.02, 1.68 | 1.55, 1.60, 1.60 |
| drone to the position sent, rms | 0.085, 0.100 m | 0.132, 0.061 m | 0.044, 0.064, 0.044 m |
| drone to the velocity sent, rms | 0.17, 0.19 m/s | 0.29, 0.13 m/s | 0.08, 0.11, 0.06 m/s |
| closest pass to a wall | 0.67, 0.89 m | 0.67, 0.70 m | 0.65, 0.68, 0.73 m |
| tour time | 65.8, 66.3 s | 67.7, 67.5 s | 96.3 (a leg replanned 6 times), 66.5, 66.4 s |
| solver | one tour on the fallback (the bug fixed since) | no failure | 2 restarts, 1 tick fell back |

With the lag modelled, the drone stays within 0.1 m/s of the 1.5 m/s cruise and follows
the setpoint about twice as closely, in the same tour time. The thrust limits and the
drag feed-forward alone do not do that. The closest passes are about the same; the
planner sets them. With 2-3 tours per column the spread between tours is large: the
earlier MPC tours in the table above peaked at 1.54-1.65 m/s, these at 1.77-1.80.

**Dead time in SITL:** the walls tour, the lag alone (`accel_lag` 0.17 s, no dead time)
against the dead time model (`dead_time` 0.2 s, `accel_lag` 0.05 s), three tours each,
flown alternately in one session:

| | lag 0.17 s | dead time 0.2 s + lag 0.05 s |
|-|-|-|
| top speed per tour (cruise 1.5 m/s) | 1.68, 1.57, 1.61 | 1.54, 1.54, 1.55 |
| drone to the position sent, rms | 0.097, 0.074, 0.058 m | 0.044, 0.047, 0.052 m |
| ... median, 90th percentile | 0.032-0.040, 0.078-0.091 m | 0.029-0.030, 0.061-0.063 m |
| drone to the velocity sent, rms | 0.19, 0.13, 0.10 m/s | 0.06, 0.08, 0.11 m/s |
| closest pass to a wall | 0.64, 0.64, 0.69 m | 0.71, 0.73, 0.75 m |
| tour time | 72.2, 67.9, 68.5 s | 67.0, 71.7, 73.9 s |

Every dead time tour tracks closer than every lag tour, and stays within 0.05 m/s of the
cruise speed; the tour times overlap (replans after blocks vary from tour to tour). The
largest errors in both are after the planner moves the stop point close (a block just
ahead): the reference stops within a tick, the drone cannot.
**In `mixed_field`** (`nav.yaml` with the dead time; the flyer scenario: a ball swinging
across the way at 1.2 m, and the sliding door at phase 40 s, from the SITL tools):

| | MpcFollower | JerkLimitedFollower |
|-|-|-|
| flyer: reached the goal | 5 of 5 | 5 of 5 |
| flyer: leg time | 36.5, 73.2, 63.2, 58.0, 48.5 s | 47.9, 34.3, 36.4, 96.7, 71.2 s |
| flyer: closest pass to the ball | 1.53, 0.48, 0.66, 1.46, 1.21 m | 0.99, 0.71, 1.43, 0.08, 0.17 m |
| flyer: top speed of the drone | 2.51 (see below), 1.55, 1.57, 1.55, 1.57 m/s | 1.76, 1.81 m/s (two recorded) |
| door: reached the goal, entries into the door | 2 of 2, none | 1 of 1, none |
| drone to the position sent, median | 0.028-0.041 m | 0.059-0.067 m |
| solver | 1 run: 4 restarts, 1 tick fell back (48 ms) | - |

How long a flyer leg takes and how close the ball comes depend on where it is when the
drone gets there (5-16 replans per leg, either follower); none of the ten aborted. The
2.51 m/s was the plan started inside a hard brake (above), on the first run (the first two
flyer runs and the first door run were flown before that fix, the others after it); every
other run stayed within 1.62 m/s.

The closest passes to the ball in this table are off: the test driver put the ball 0.24 m
too high. PX4's local frame, which the stack's map uses, starts at the x500's `base_link`
as spawned, 0.24 m above the world's ground, and the driver compared the drone in that
frame with the ball in the world's. Measured again with the frame fixed, as the gap between
the drone's 0.9 x 0.9 x 0.6 m box and the ball, 4 of 6 later runs came within 0.13 m. The
cause is not the follower: the controller server's dodge lifts the drone past the ball as
it arrives.

**When a solve fails.** qpOASES runs with its full linear independence tests
(`enableFullLITests`). The QP's constraints come in groups that share one slack, and the
polygons' sides are nearly parallel, so its active set is often degenerate. Without the
tests, qpOASES failed on about 0.3 % of the solves while braking hard ("abnormal termination
due to TQ factorisation"), even when started again from cold. That was 3 runs in `mixed_field`
SITL, all while braking for the flying ball. With the tests it failed on none of 26,500
solves in a braking stress test (paths cut short by a stop point that jumps close, then
spliced), at the same cost. A solve that still fails, or that `mpc.max_iterations` (150 in
`nav.yaml`, about 30 ms) cuts short, does not jump to the jerk-limited setpoint. The tick
goes on with the last plan's jerks for up to 0.3 s, so the acceleration sent still changes
by at most the jerk limit per tick. After 0.3 s, or with no plan yet, the tick sends the
jerk-limited setpoint and the MPC starts again from it. A failed solve still gets a new
qpOASES instance: after one failure qpOASES refuses every later problem, because it
hot-starts from the last one it solved. A solve cut short keeps its instance and goes on
from where it stopped. Warnings count all three cases. qpOASES' own CPU-time limit does
nothing in CasADi's build, because its clock always reads -1 s; hence an iteration limit.
A new path that does not continue the current motion
(more than 1.5 x `max_deviation` or 0.5 m/s away from it) also starts from the reference.
A plan that starts from the reference takes its acceleration only within what the MPC can
take back under `max_jerk` (along the path within [-2, 1] x `max_accel`, braking within
sqrt(2 `max_jerk` v)): the reference can stop within a tick when the stop point jumps
close, and a plan started inside that brake (`dead_time` ahead) flew 2 m/s backwards once
in SITL.

**Cost:** about 1.5 ms per solve on a desktop CPU (63 variables, 1080 constraints, qpOASES
hot-started). A solve after the stop point jumps close takes up to about 126 working-set
changes of about 0.2 ms each, so 1 in 100 takes over 12 ms and the slowest about 30 ms.
CPU only.

The `mpc.*` parameters are read at configure; the shared limits (`max_speed` and the rest)
can still be changed at runtime. The QP's matrices do not depend on the state or the
reference, so CasADi builds them once at configure.

### Installing CasADi

CasADi has no Ubuntu package for its C++ library: build it from source, with its bundled
qpOASES (it needs LAPACK: `liblapack-dev`).

```bash
mkdir -p ~/casadi_src && cd ~/casadi_src
wget https://github.com/casadi/casadi/releases/download/3.8.2/casadi-3.8.2.tar.gz
tar xzf casadi-3.8.2.tar.gz && cd casadi-3.8.2 && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/casadi_install \
  -DWITH_PYTHON=OFF -DWITH_EXAMPLES=OFF -DWITH_LAPACK=ON -DWITH_QPOASES=ON \
  -DWITH_NO_QPOASES_BANNER=ON -DWITH_SUNDIALS=OFF -DWITH_BUILD_SUNDIALS=OFF -DWITH_IPOPT=OFF
make -j$(nproc) && make install
```

`uav_controllers` looks for it in `$CASADI_ROOT` and `~/casadi_install` and links it with
an rpath (no `LD_LIBRARY_PATH` needed). Without CasADi the package still builds, without
`MpcFollower`, and says so at configure.

## Tests

The speed profile (corner speeds, a corner cut into small bends) and the follower with its
runtime limits, turning toward a path behind it before moving, and facing the way through a
corner. With CasADi, also the MPC alone (the lag model against a fine integration, the
speed, tilt and thrust limits on a climb and a descent, a vehicle that lags, a sharp corner,
solve time), the x500's numbers from its Gazebo model, and the MPC follower against the
jerk-limited one (straight leg, corner, drag feed-forward, the lead of the acceleration sent
with a lag, stop point, spliced path), with a dead time (the acceleration sent leads the
motion by it; a vehicle with PX4-like gains, 0.2 s dead time and 0.05 s lag tracked
closer than with the lag model; a spliced path; a hard brake just ahead; a new path after
a hover), and the solver: no failure on spliced paths, with and without a dead time, nor
while braking for blocks that jump close; solves cut short go on with the last plan:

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
