# uav_controller_server

The only node that talks to PX4. It flies paths as smooth trajectories (`follow_path`),
rechecks them against the newest map, gets out of the way of what comes at the vehicle, and
drives PX4 as a flight mode of its own ("UAV Nav") or in OFFBOARD, with PX4's failsafes and
the pilot always taking precedence. Part of [uav_nav](../README.md); the default path
follower is in [uav_controllers](../uav_controllers/README.md).

| | |
|-|-|
| In | `voxel_map`, `dynamic_obstacles`, `/fmu/out/vehicle_odometry`, `vehicle_status`, `vehicle_command_ack`, `battery_status`, `vehicle_land_detected`, `vehicle_local_position`, `failsafe_flags` |
| Out | `/fmu/in/trajectory_setpoint`, `vehicle_command` (and `offboard_control_mode` in OFFBOARD), the "UAV Nav" mode registration (px4_ros2), `~/state` (`ControllerState`), `~/trajectory` (`nav_msgs/Path`) |
| Actions, services | `follow_path` (`uav_nav_msgs/FollowPath`), `~/get_replan_start` (`GetReplanStart`), `~/land`, `~/takeoff` (`std_srvs/Trigger`); calls `/map_server/reset_map` on takeoff |
| Parameters | `controller_server:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml) |

| Header | |
|-|-|
| `controller_server.hpp` | `ControllerServer`: PX4 control, `follow_path`, `get_replan_start` |
| `px4_mode.hpp` | the "UAV Nav" PX4 flight mode and its takeoff executor (px4_ros2) |
| `px4_link.hpp` | PX4 command answers and retries, fit-to-fly checks (no ROS) |
| `px4_frames.hpp` | NED/FRD ⇄ map frame (NWU or ENU) conversions |

## Following a path

A waypoint list fed to PX4 as bare position setpoints makes the drone surge toward each
waypoint and brake at it. Instead, the path is flown as a trajectory. How the reference moves
along the path is a plugin, the way Nav2's controller server loads its controllers:
`path_follower.plugin` names a `uav_nav_core::PathFollower`. The server keeps everything
measured along the path (where the reference is, where it must stop, splicing, the block
check, the replan start, the feedback). Each tick (`rate_hz`, 20 Hz) the plugin moves the
reference and returns the setpoint, so an MPC or a trajectory optimiser can replace the
follower without touching any of that: `uav_controllers::MpcFollower` does
([uav_controllers](../uav_controllers/README.md#mpc-follower)).

- **Splicing:** a new `follow_path` goal replaces the running one without stopping
  (`REPLACED`). The new path is joined onto the current reference, so position and speed
  stay continuous.
- **Slower close to obstacles** (`clearance_speed`): at each path vertex the follower's
  speed is capped at `min_speed` + `per_metre` · the robot box's clearance there (0.6 m/s +
  1.5 per metre: 0.9 m/s at 0.2 m, the full 1.5 m/s from 0.6 m), computed when the path
  starts. Close to a wall the vehicle's tracking error (PX4's overshoot, ~0.2 m at speed)
  has less room. "Following path: ..." reports the lowest cap. `per_metre: 0` turns it off.
- **Cancel:** cancelling the goal brakes along the path, then hovers.
- **Replan start** (`~/get_replan_start`): where the next plan must start: the hold point
  when hovering, the end of the current segment for the next segment, or the point the
  reference will have reached after the solve time, since it keeps moving meanwhile.

## Blocked paths

At `block_check_rate_hz` (5 Hz) the controller rechecks the rest of the path against the
newest map and the moving objects, each where it will be while the reference may get to each
point of the path (by the arc length from the reference; while a dodge has the vehicle off
the path, where the vehicle is). When newly mapped obstacles or a moving object block it:

- **The drone keeps flying.** It brakes along the path only if the blocked section is within
  reach, stopping `stop_margin` (0.5 m) before it, and reports `blocked` in the feedback.
- **The navigator replans** from just ahead of the reference, with a fresh global route.
- **The new path is spliced on**, as above.

## Unseen space

The planner treats space nothing has seen as free, so a path may lead behind a wall corner
or over a wall top into space no sensor has looked at. The controller does not fly into it
at speed: every tick the stop point it gives the follower stays before the first part of the
path, within `seen_space.check_distance` (6 m) ahead, whose robot box the sensors have seen
less than `seen_space.min_fraction` (60 %) of. The follower's braking profile then keeps the
drone able to stop in seen space, whatever its speed. The stop point is always at least
`seen_space.lead` (0.5 m) ahead of the reference, so the drone still moves into unseen space,
at the speed that can stop within it (about 0.6 m/s), until the sensors see it, and never
stalls. The front depth camera faces the way of travel, so what is ahead gets seen. The log
says `Slowing down: unseen space ... ahead` when it brakes for it, and the diagnostics report
the share of path time it did. `seen_space.enabled: false` turns it off.
On a steep climb (the path more than 45° up) the lead is `seen_space.climb_lead` (1 m): the
lidar cannot see straight up, so every climb goes into unseen space. A climb brakes by
cutting thrust, without the tilt a horizontal stop needs, and an overhead obstacle wider than
the lidar's blind cone has been seen at an angle on the way. Climbs then go at about 1 m/s
instead of 0.6 m/s. In SITL it slows the drone mostly where a path climbs
over a wall it has not seen the top of, or turns round a wall end; tour times were unchanged
(walls tour, wall-end corner, obstacle course: within the run-to-run spread).

## Avoiding what comes at the vehicle

**Dodging.** Braking does not help against an object that comes at the vehicle. Each tick
the controller checks whether staying where it is told to be would meet a moving object
within `dodge.horizon` (2 s). It checks in time: the vehicle's box, grown by `dodge.margin`
(0.3 m), against each object's box where that object will be at each 0.1 s step. The
object moves on at its velocity, and an object that isn't flying reaches down to the
ground. If staying would meet one, the controller tries these moves of the commanded
position:
- staying;
- back to the path;
- aside, in 8 directions, by 0.8 m or 1.6 m;
- down by 0.5 m or 1 m, or up by 0.5 m to 2 m.

Each move is flown in time, starting after PX4's `dodge.reaction_delay` (0.3 s), at
`dodge.climb_rate` (1 m/s), and checked over the horizon plus 1.5 s. Backing away along
the object's path only puts the meeting off, and the extra 1.5 s rules it out. A move must
stay within `bounds.min` z and `bounds.ceiling`, through free space in the map. The move
kept is the one that stays clearest, with a small cost for moving far. A dodge underway
keeps its target while that stays clear.

Going back to the path, at 0.4 m/s, waits until nothing has come at the vehicle for
`dodge.hold_time` (1 s), and until the way back itself stays clear. A point kept aside
that the moving path brings into the map's obstacles is left at once. The dodge applies on
top of whatever is commanded, its speed added to the velocity sent, so the path, its
checks and the replans carry on underneath. The follower is given the vehicle's position
without the dodge, so a dodge aside does not count as the vehicle lagging. The warning
reads "Moving object coming at the vehicle: moving N m aside|down|up out of its way".

The dodge used to climb over the object's box swept along its path, and nothing else. In
`mixed_field` a drone hovering under the flying ball's path climbed 2 m at 1 m/s past the
ball's side as the ball arrived. Measured as the gap between the drone's 0.9 x 0.9 x 0.6 m
box and the ball, 4 of 6 runs came within 0.13 m. Others came back down onto the ball once
it was below the lidar's view.

**Safety filter.** On top of the follower and the dodge, every tick
(`safety_filter`, a control barrier function): for each moving object whose box, grown by
the vehicle's half size and `margin` (0.2 m), is within `range` (3 m), h is the vehicle
centre's signed distance to that box and n its direction. The velocity sent is changed as
little as possible so that n · (v − u) ≥ −`alpha` · h, u being the object's velocity: the
distance may shrink at most at `alpha` (1/s) times itself, so it never reaches zero (with
an ideal velocity tracker). The map's nearest voxels count as still boxes, so that backing
away from an object does not run the vehicle into a wall. The constrained velocity (a few
half-spaces and the `max_speed` box) is found exactly by Hildreth's dual coordinate ascent,
in microseconds. What the filter changes moves the position sent too, like the dodge's
offset; once nothing is in the way it goes back to the path at `return_rate` (0.5 / s) per
metre off it, through the filter as well. Where the dodge chooses among fixed moves after a
threat, the filter acts continuously, from the first moment something within range
approaches, and only by as much as needed; trapped between an object and a wall it does the
best it can and reports it. The warning reads "Safety filter: moving object N m away,
velocity changed by M m/s".

**Stepping out of the way.** An object too large to be tracked as moving (a turning bar, a
sliding door) is only in the map, and the path check looks ahead. While hovering, the
controller checks its hold point with the robot box grown by `escape.trigger_margin`
(0.15 m); when something is in it, the hold point moves the shortest way out, up or aside, to
free space plus `escape.margin` (0.3 m), within `escape.max_distance` (2 m) ("Something came
into the vehicle's space: moving N m aside out of it"). Only something that *came in*
counts: the box must have been free at that hold point first. Right after takeoff the map
around the vehicle is still filling in, and what is there from the start of a hover did not
come at it (the drone used to step 0.4–0.5 m aside after takeoff with nothing near). Only
what is in the map counts too, not the planner's "unseen space under an overhang".

## Landing

`~/land` (`std_srvs/Trigger`), while hovering with no path: PX4's Land mode
(`VEHICLE_CMD_NAV_LAND`) descends straight down, detects the ground and disarms. The state
is `LANDING` until then, then `PRE_OFFBOARD` with `on_ground_hold`: no automatic arming
(`auto_arm`) until `~/takeoff` asks for it. The navigator calls both, at the goal and for the
next one. A pilot who arms it meanwhile flies it as usual. Leaving Land for another mode
during the descent is a takeover. The controller also publishes `home` (where the vehicle
first armed on the ground, not moved by a takeoff after a landing) and the battery in `~/state`, for the navigator's return home.

## Flight state machine

```mermaid
stateDiagram-v2
    [*] --> WAIT_FOR_ODOM
    WAIT_FOR_ODOM --> PRE_OFFBOARD: odometry received
    PRE_OFFBOARD --> TAKEOFF: in its mode + armed (pilot, or auto_arm)
    PRE_OFFBOARD --> HOVER: already airborne (land detector)
    TAKEOFF --> HOVER: takeoff altitude reached
    HOVER --> FOLLOW_PATH: follow_path goal
    FOLLOW_PATH --> FOLLOW_PATH: new follow_path goal (spliced)
    FOLLOW_PATH --> HOVER: goal reached / cancelled
    FOLLOW_PATH --> PRE_OFFBOARD: pilot or PX4 failsafe leaves the mode / disarms
    FOLLOW_PATH --> HOVER: no valid position estimate
    HOVER --> LANDING: ~/land (PX4's Land mode)
    LANDING --> PRE_OFFBOARD: disarmed on the ground (waits for ~/takeoff)
    LANDING --> PRE_OFFBOARD: pilot leaves Land
```

The state is published on `~/state` (`uav_nav_msgs/ControllerState`, transient local, on
change and at 2 Hz).

## How it drives PX4

`px4.interface` selects one of two ways:

- **`external_mode`** (default): the controller registers a flight mode of its own, "UAV Nav"
  (`px4.mode_name`), with the [PX4 ROS 2 Interface
  Library](https://github.com/Auterion/px4-ros2-interface-lib). It shows up in QGroundControl
  and on the RC mode switch next to PX4's own modes, and PX4 treats it as one of them: its
  failsafes, its arming checks and its mode requirements (a valid local position) apply.
  The library needs a plain `rclcpp::Node`, so the mode lives on a helper node
  (`controller_server_px4_mode`) spun on a thread of its own; the controller hands it the
  latest setpoint, which it sends at `rate_hz` while PX4 has the mode selected. If PX4 is not
  up yet, registration is retried every few seconds. PX4 infers a takeoff from position
  setpoints only in OFFBOARD, so the mode is registered with a mode executor: armed in the
  mode on the ground, it flies PX4's own Takeoff mode to `takeoff_altitude` above home, then
  hands over to the mode, and the controller holds where the takeoff ended. Armed in the
  mode in the air, it hands over at once.
- **`offboard`**: PX4's OFFBOARD mode. The controller streams `OffboardControlMode` and a
  setpoint at `rate_hz`; PX4 needs more than 2 Hz to accept and keep OFFBOARD, so
  deactivating the controller makes PX4 fail over (`COM_OF_LOSS_T`, `COM_OBL_RC_ACT`).

Either way the setpoint carries position, velocity and acceleration (feed-forward) and yaw.
Messages to PX4 go out with `timestamp` 0, which PX4 replaces with its own clock on arrival.
The PX4 topic names default to the right ones for the bridge in use: uXRCE-DDS adds a `_vN`
suffix to versioned messages, PX4's native Zenoh bridge does not.

**Before a goal:**

- With `auto_arm` the controller selects its mode and arms the vehicle itself, which is meant
  for simulation. Otherwise the pilot does both from the RC or ground station.
- **Already flying:** with `auto_arm`, a vehicle that is airborne in another mode (in Hold
  after a takeoff from the RC or the PX4 shell, say) is taken over in the air: the
  controller selects its mode and hovers where the vehicle is. Not during PX4's own Takeoff
  mode, nor while PX4's failsafe flies it, nor armed on the ground in another mode. Without
  `auto_arm`, the pilot selects "UAV Nav" in the air for the same result.
- **PX4's answers:** every mode change and arm request is checked against PX4's
  `VehicleCommandAck`. A refusal (denied, rejected, failed, or no answer within 1.5 s) is
  logged once with the result ("PX4 refused ARM: DENIED"), shown on `/diagnostics`, and
  doubles the wait before the next try, from 1 s up to 8 s, so a vehicle that cannot arm is
  not sent a command every second.
- **Fit to fly:** the controller does not arm a vehicle whose battery is below
  `safety.min_battery_to_fly` (30 %) or at `safety.refuse_battery_warning` (low) or worse, or
  that has no valid position or velocity estimate (`vehicle_local_position`). In the
  external mode the same reason fails PX4's arming check for the mode, so the pilot cannot
  arm in it either ("UAV Nav: navigation not ready" in QGroundControl).
- Once armed on the ground it asks the map server to reset the map (`/map_server/reset_map`).
  It then climbs to `takeoff_altitude` (2 m): with its own setpoints in OFFBOARD, through
  PX4's Takeoff mode in the external mode. Whether it is already airborne comes from PX4's
  land detector.

**Pilot or PX4 takes over:** if the vehicle leaves the controller's mode or is disarmed, the
path is dropped and the `follow_path` goal aborted: `FAILSAFE` with the reasons from PX4's
`FailsafeFlags` ("PX4 failsafe: battery low") when PX4's failsafe did it, `PILOT_OVERRIDE`
otherwise. The failsafe flags naming the cause can arrive a moment after the mode change, so
the controller waits up to 1 s for them, and reports only flags that were not already set
before the flight (headless SITL always lacks RC and a ground station), with the battery
level. Not every trigger has a flag: PX4's distance-aware return (`COM_LOW_BAT_ACT` 3) fired
in SITL at 28 % with no flag and no battery warning set, and is then reported as "PX4
failsafe, no failsafe flag set (battery at 28 %)". Paths sent while the pilot or PX4 flies
the vehicle are refused with the same code and reason. The navigator then ends the
navigation at once with that reason: no wait, climb or back up runs, since none may command
a vehicle the pilot or PX4 is flying. The controller will not select its mode again until
the vehicle has been disarmed, so it never fights the pilot or the failsafe. What PX4 does
then (return, land, hold) is PX4's configuration.

**Position estimate lost:** a path cannot be flown without a valid position or velocity
estimate. The controller ends it (`VEHICLE_NOT_READY`) and holds, rejects new paths, and
reports ERROR; PX4's own failsafe for it takes over.

## PX4 parameters

[`uav_nav_bringup/config/px4/uav_nav_params.txt`](../uav_nav_bringup/config/px4/uav_nav_params.txt)
holds the settings the stack relies on, as `param set-default` lines. On a vehicle copy the
file to the SD card as `/etc/extras.txt`; `run_px4_sitl.sh` applies it in SITL.

| Parameter | Value | Why |
|-|-|-|
| `COM_OF_LOSS_T`, `COM_OBL_RC_ACT` | 1 s, Hold | the OFFBOARD stream stopped: hold rather than return straight home through obstacles |
| `NAV_DLL_ACT` | Return (0 in headless SITL) | ground station lost |
| `COM_LOW_BAT_ACT` | return at critical, land at emergency | the battery failsafe the controller hands over to |
| `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST`, `GF_ACTION` | 40 m, 10 m, Hold | a fence just outside `bounds` and `bounds.ceiling` |
| `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN` | 5, 2, 1.5 m/s | PX4 clips velocity setpoints to them: above the path follower (1.5 m/s) and the dodge (1 m/s up), a cap on a runaway setpoint |
| `MPC_XY_VEL_P_ACC`, `MPC_XY_VEL_I_ACC` | 3.0, 0.1 (SITL only, set by `run_px4_sitl.sh`) | the simulated x500's velocity loop: peak speed 1.61–1.62 m/s at a 1.5 m/s cruise instead of 1.70–1.73 with PX4's 1.8 and 0.4. Not in the parameter file: a real airframe needs its own tuning |

Review the return altitude (`RTL_RETURN_ALT`) and RC-loss behaviour (`COM_RCL_EXCEPT`) for
the site; the file explains both.

## Checked in SITL

PX4 main, Zenoh, `recovery_course` and `obstacle_course`:

- **Registration and takeoff:** "UAV Nav" registered as nav_state 23. With the compass failed
  (`failure mag off`), PX4 refused ARM (`TEMPORARILY_REJECTED`) and the retries came after
  2, 4 and 8 s; once the compass was back, PX4 accepted, its Takeoff mode climbed to 2 m in
  7 s and handed over to the mode.
- **Flights:** the recovery course (walker, barrier) and the four obstacle-course legs were
  all reached in the mode. Obstacle course: 37.6 / 28.8 / 24.5 / 17.1 s, against
  45.2 / 33.0 / 33.3 / 16.9 s in OFFBOARD before the pose-timestamp change, no false moving
  objects.
- **Battery failsafe** (simulated battery drained to 5 %): PX4 returned and landed. The path
  ended with `FAILSAFE`, the navigation was aborted at once and no recovery started. In
  OFFBOARD the reason was "battery critical (7 %)"; in the external mode PX4's
  distance-aware return came first, at 24–28 %, with no flag to name it.
- **Pilot takeover** (Hold selected mid-leg): the path ended with `PILOT_OVERRIDE` and the
  navigation was aborted. A goal sent meanwhile waits; selecting "UAV Nav" again in the air
  hands over at once and the goal is flown.

## Health

`controller_server: controller` on `/diagnostics` turns WARN or ERROR when:

- odometry is older than `odometry_timeout` (0.5 s): ERROR when airborne;
- there is no vehicle status, or the external mode is not registered;
- PX4 is in failsafe, or there is no valid position estimate in the air (ERROR);
- the pilot or a failsafe took over, or the vehicle is not ready to fly (battery, estimator);
- PX4 refused a command;
- it is following a path on a map older than `map_timeout`.

It also reports the state, PX4 interface, mode and its nav_state, armed, battery, landed,
failsafe flags, command refusals, the last takeover, the follower plugin, input ages,
position, speed, distance left, blocked, and the escapes.

## Tests

PX4 command retries backing off on refusals and missing answers, and the battery and
estimator checks before a flight:

```bash
colcon test --packages-select uav_controller_server && colcon test-result --verbose
```
