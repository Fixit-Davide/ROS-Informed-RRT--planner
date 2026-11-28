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
};

// speedLimit(s) is the highest speed at s from which the vehicle can still slow down, at
// max_accel, to every corner speed ahead and to rest at the end. Corner speeds come from the
// lateral acceleration limit with the discrete curvature turn_angle / segment_length.
class SpeedProfile
{
public:
  SpeedProfile() = default;
  // Throws std::invalid_argument unless max_speed, max_accel and max_lateral_accel are > 0.
  SpeedProfile(std::shared_ptr<const uav_nav_core::ArcLengthPath> path, const Limits & limits);

  bool empty() const {return !path_ || path_->empty();}
  double speedLimit(double s) const;

private:
  std::shared_ptr<const uav_nav_core::ArcLengthPath> path_;
  std::vector<double> vmax_;  // speed limit at each vertex (after the backward pass)
  Limits limits_;
};

}  // namespace uav_controllers

#endif  // UAV_CONTROLLERS__SPEED_PROFILE_HPP_
