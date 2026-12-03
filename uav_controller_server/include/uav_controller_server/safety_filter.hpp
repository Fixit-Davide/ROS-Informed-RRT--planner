// A control barrier function (CBF) safety filter: the velocity sent is changed as little as
// possible so that the vehicle's distance to each nearby box cannot shrink faster than it
// allows. For a box (grown by the vehicle's half size and a margin) moving at velocity u, with
// h the vehicle centre's signed distance to it and n = grad h, the filter keeps
//     dh/dt = n . (v - u) >= -alpha * h,
// so h decays at most exponentially towards 0 and never crosses it (with an ideal velocity
// tracker). A static box is one with u = 0. The velocity kept is the closest to the one
// asked for that meets every such constraint (a quadratic program over a few half-spaces,
// solved exactly by Hildreth's dual coordinate ascent), within max_speed.
//
// It acts continuously, from the first moment an object comes within range and approaches,
// and only by as much as needed, where the dodge (dodge.hpp) chooses among fixed moves; it
// sits on top of whatever the follower and the dodge command.
#ifndef UAV_CONTROLLER_SERVER__SAFETY_FILTER_HPP_
#define UAV_CONTROLLER_SERVER__SAFETY_FILTER_HPP_

#include <vector>

#include <Eigen/Core>

namespace uav_controller_server
{

// A box the vehicle's centre must stay out of: the object's box grown by the vehicle's half
// size and the margins.
struct BarrierBox
{
  Eigen::Vector3d centre{Eigen::Vector3d::Zero()};
  Eigen::Vector3d half{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
};

struct SafetyFilterSettings
{
  double alpha{1.0};       // [1/s] how fast the distance may shrink, per metre of it
  double range{3.0};       // [m] boxes farther than this are left out
  double max_speed{2.0};   // [m/s] of the velocity kept (per axis)
  int iterations{100};     // of the dual ascent
};

struct SafetyResult
{
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  int constraints{0};       // boxes within range
  bool active{false};       // the velocity was changed
  bool feasible{true};      // every constraint met (false: the best the ascent found)
  double least_distance{0.0};  // [m] smallest h of the boxes within range (range if none)
};

// Signed distance from p to the box (negative inside: minus the depth to the nearest face),
// and its gradient (unit; outward through the nearest face inside).
double boxDistance(
  const Eigen::Vector3d & p, const Eigen::Vector3d & centre, const Eigen::Vector3d & half,
  Eigen::Vector3d * gradient);

// The velocity closest to `desired` that keeps the vehicle at `position` out of the boxes.
SafetyResult filterVelocity(
  const Eigen::Vector3d & position, const Eigen::Vector3d & desired,
  const std::vector<BarrierBox> & boxes, const SafetyFilterSettings & settings);

}  // namespace uav_controller_server

#endif  // UAV_CONTROLLER_SERVER__SAFETY_FILTER_HPP_
