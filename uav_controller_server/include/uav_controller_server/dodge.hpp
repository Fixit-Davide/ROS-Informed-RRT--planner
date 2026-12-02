// The dodge's choice of move: where the vehicle goes to get out of the way of moving objects
// that come at it, and when it may go back to its path.
//
// Each candidate move (stay, back to the path, sideways in 8 directions, up or down) is
// flown in time: the vehicle starts after PX4's reaction delay, at the dodge speed, and
// at each time step its box is checked against each object's box where that object will be
// at that time (moving on at its velocity; one not flying reaches down to the ground). A
// threat is staying put meeting one within the horizon; a move is checked for `after`
// seconds more. The move kept is the one that stays clearest, by up to `cap`, with a small
// cost for moving far; a dodge underway keeps its target while that stays clear. The
// vehicle goes back to its path only when that move stays clear.
//
// It replaces a dodge that only climbed, until the vehicle was over the object's box swept
// along its path: a drone hovering under a flying ball's path climbed 2 m at 1 m/s past the
// ball's side as the ball arrived (its box came within 0.1 m of the ball in 4 of 6 SITL
// runs, and into it in some), and came back down onto the ball once it was out of view.
#ifndef UAV_CONTROLLER_SERVER__DODGE_HPP_
#define UAV_CONTROLLER_SERVER__DODGE_HPP_

#include <functional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace uav_controller_server
{

// A moving object now: its box (grown by the obstacle margin) and velocity.
struct DodgeObject
{
  Eigen::Vector3d centre{Eigen::Vector3d::Zero()};
  Eigen::Vector3d half{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  bool floating{false};  // false: its box reaches down to ground_z
};

struct DodgeSettings
{
  Eigen::Vector3d half{0.75, 0.75, 0.6};  // vehicle half size plus the dodge margin [m]
  double horizon{2.0};       // [s] looked ahead for a threat
  // [s] a move (and the way back) must also stay clear this long after the horizon, the
  // vehicle there: backing away along the object's path only puts the meeting off.
  double after{1.5};
  double time_step{0.1};     // [s] of the check
  double speed{1.0};         // [m/s] of a dodge
  double return_speed{0.4};  // [m/s] back to the path
  double delay{0.3};         // [s] before the vehicle starts to move (PX4 reaching it)
  double floor{0.5};         // [m] lowest the vehicle's centre may go
  double ceiling{6.5};       // [m] highest
  double ground_z{0.0};      // [m] objects not flying reach down to this
  std::vector<double> lateral{0.8, 1.6};                      // [m] sideways moves tried
  std::vector<double> vertical{-1.0, -0.5, 0.5, 1.0, 1.5, 2.0};  // [m] from the path's height
  double cap{0.5};           // [m] clearance beyond this counts no more
  double free_step{0.2};     // [m] along a move, of the free-space check
};

struct DodgeChoice
{
  bool threat{false};    // staying where it is does not stay clear over the horizon
  bool back_ok{true};    // going back to the path stays clear
  bool here_free{true};  // the vehicle may be where the dodge has it now (the path moves on)
  Eigen::Vector3d target{Eigen::Vector3d::Zero()};  // offset from the path to go to
  double clearance{0.0};  // [m] least separation of that move (negative: they overlap)
};

// Distance between two boxes if apart; minus the least overlap (along one axis) if not.
double separation(const Eigen::AlignedBox3d & a, const Eigen::AlignedBox3d & b);

// Least separation over `time` [s] between the vehicle, moving from `from` to `to` (offsets
// from `base`) at `speed` after the delay, and the objects.
double moveClearance(
  const Eigen::Vector3d & base, const Eigen::Vector3d & from, const Eigen::Vector3d & to,
  double speed, double time, const std::vector<DodgeObject> & objects, const DodgeSettings & s);

// `base`: where the vehicle is told to be without the dodge; `offset`: the dodge now;
// `previous`: the target it was going to (kept when as good); `free(p)`: the vehicle may be
// at p (the map).
DodgeChoice chooseDodge(
  const Eigen::Vector3d & base, const Eigen::Vector3d & offset, const Eigen::Vector3d & previous,
  const std::vector<DodgeObject> & objects, const DodgeSettings & s,
  const std::function<bool(const Eigen::Vector3d &)> & free);

}  // namespace uav_controller_server

#endif  // UAV_CONTROLLER_SERVER__DODGE_HPP_
