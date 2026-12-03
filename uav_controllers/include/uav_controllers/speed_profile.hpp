// Speed limit along an ArcLengthPath, for the jerk-limited path follower.
#ifndef UAV_CONTROLLERS__SPEED_PROFILE_HPP_
#define UAV_CONTROLLERS__SPEED_PROFILE_HPP_

#include <memory>
#include <vector>

#include "uav_nav_core/arc_length_path.hpp"

namespace uav_controllers
{

struct Limits
{
  double max_speed{1.5};          // [m/s]
  double max_accel{1.0};          // [m/s^2] along the path
  double max_lateral_accel{1.0};  // [m/s^2] in corners
  double max_jerk{2.0};           // [m/s^3] rate of change of the along-path acceleration
  // [m] how far the vehicle may cut or overshoot a corner: the corner speed is at most that
  // of an arc at max_lateral_accel that stays within this of the corner point; 0: off.
  double corner_deviation{0.15};
};

// speedLimit(s) is the highest speed at s from which the vehicle can still slow down, at
// max_accel, to every corner speed ahead and to rest at the end. Corner speeds come from the
// lateral acceleration limit with the discrete curvature turn_angle / segment_length, and
// at most the speed of the arc that turns the corner within corner_deviation of it: a turn
// angle theta needs the radius r = corner_deviation / (1 / cos(theta / 2) - 1), so
// v = sqrt(max_lateral_accel * r) (0.6 m/s at 90 deg, 1.35 m/s at 45 deg with 0.15 m and
// 1 m/s^2). The discrete curvature alone barely slows a sharp corner between long segments.
// theta is the turn across kCornerWindow on either side of the vertex (at least the turn at
// the vertex itself), so several small bends close together count as the corner they make.
class SpeedProfile
{
public:
  static constexpr double kCornerWindow = 0.5;  // [m] each side of a vertex

  SpeedProfile() = default;
  // Throws std::invalid_argument unless max_speed, max_accel and max_lateral_accel are > 0.
  // vertex_caps: a highest speed at each vertex of the path, on top of the limits, held
  // along each segment at the lower of its two ends' (empty: none; another size is ignored;
  // a negative cap is no cap).
  SpeedProfile(
    std::shared_ptr<const uav_nav_core::ArcLengthPath> path, const Limits & limits,
    const std::vector<double> & vertex_caps = {});

  bool empty() const {return !path_ || path_->empty();}
  double speedLimit(double s) const;

private:
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  std::vector<double> vmax_;  // speed limit at each vertex (after the backward pass)
  std::vector<double> caps_;  // vertex caps (empty: none); a segment keeps the lower of its two
  Limits limits_;
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__SPEED_PROFILE_HPP_
