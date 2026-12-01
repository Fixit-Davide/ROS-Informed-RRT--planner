# uav_nav_msgs

Messages, actions and services of the [uav_nav](../README.md) servers. Goals come in through
Nav2's own `nav2_msgs/NavigateToPose`.

| Interface | Kind | Between | What it carries |
|-|-|-|-|
| `VoxelMap` | msg | map_server → planner, controller, behavior, perception | the occupied voxels (resolution + cell coordinates); `uav_nav_core::VoxelMap` in the container, zero-copy |
| `VoxelMapUpdate` | msg | map_server → outside subscribers | voxels added / removed and seen chunks per snapshot, keyframes |
| `DynamicObstacle`, `DynamicObstacleArray` | msg | perception → everyone | position, velocity, size and recent trail of each moving object, and whether it flies with the space under it seen empty (`floating`: its box is not taken down to the ground) |
| `ControllerState` | msg | controller_server → navigator, behavior_server | flight state (with `LANDING`), vehicle position, hold point, home (where it first armed on the ground), whether it waits on the ground after a landing, battery |
| `ComputePath` | action | navigator → planner_server | goal: start, goal, solve time, max altitude; result: path, route, `final` |
| `FollowPath` | action | navigator, behavior_server → controller_server | a path; a new goal replaces the old one; feedback: distance left, speed, `blocked` |
| `Climb`, `BackUp`, `Wait` | action | navigator → behavior_server | the recoveries |
| `GetReplanStart` | srv | navigator → controller_server | where the next plan must start |
| `SaveMap`, `LoadMap` | srv | client → map_server | the map to / from a Bonxai file |

The full field lists are in [`msg/`](msg/), [`action/`](action/) and [`srv/`](srv/). How they
fit together: [bringup](../uav_nav_bringup/README.md#how-the-servers-communicate).
