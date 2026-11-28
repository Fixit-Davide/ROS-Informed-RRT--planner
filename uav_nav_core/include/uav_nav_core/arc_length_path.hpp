// A polyline parameterised by arc length: the geometry of the path the controller server
// follows, shared with its path follower plugin. No speed or time information here: how fast
// the reference moves along the path is the follower's business.
#ifndef UAV_NAV_CORE__ARC_LENGTH_PATH_HPP_
#define UAV_NAV_CORE__ARC_LENGTH_PATH_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace uav_nav_core
{

class ArcLengthPath
{
public:
  ArcLengthPath() = default;
  // Repeated points are dropped (zero-length segments have no tangent). Fewer than two
  // distinct points give an empty path.
  explicit ArcLengthPath(const std::vector<Eigen::Vector3d> & points);

  bool empty() const {return points_.size() < 2;}
  double length() const {return s_.empty() ? 0.0 : s_.back();}
  const std::vector<Eigen::Vector3d> & points() const {return points_;}
  const Eigen::Vector3d & end() const {return points_.back();}

  // Point at arc length s, clamped to [0, length()].
  Eigen::Vector3d position(double s) const;
  // Unit vector along the path at s.
  Eigen::Vector3d tangent(double s) const;
  // Index i of the segment [points[i], points[i+1]] that contains s.
  std::size_t segmentIndex(double s) const;
  // Arc length of the vertex i.
  double vertexArcLength(std::size_t i) const {return s_.at(i);}
  // Arc length of the point of the path closest to p.
  double project(const Eigen::Vector3d & p) const;
  // Points of the path between arc lengths s0 and s1 (both ends included).
  std::vector<Eigen::Vector3d> slice(double s0, double s1) const;

private:
  std::vector<Eigen::Vector3d> points_;
  std::vector<double> s_;  // arc length of each vertex
};

}  // namespace uav_nav_core

#endif  // UAV_NAV_CORE__ARC_LENGTH_PATH_HPP_
