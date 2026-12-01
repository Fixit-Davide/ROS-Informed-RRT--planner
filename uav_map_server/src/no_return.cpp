#include "uav_map_server/no_return.hpp"

#include <algorithm>
#include <cmath>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace uav_map_server
{

Eigen::Vector3d rayDirection(
  const LidarGeometry & g, size_t rows, size_t cols, size_t row, size_t col)
{
  const double el = rows > 1 ?
    g.vertical_min + (g.vertical_max - g.vertical_min) * static_cast<double>(row) /
    static_cast<double>(rows - 1) : 0.5 * (g.vertical_min + g.vertical_max);
  const double az = cols > 1 ?
    g.horizontal_min + (g.horizontal_max - g.horizontal_min) * static_cast<double>(col) /
    static_cast<double>(cols - 1) : 0.5 * (g.horizontal_min + g.horizontal_max);
  return {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
}

NoReturnRays findNoReturnRays(
  const sensor_msgs::msg::PointCloud2 & cloud, const LidarGeometry & g, size_t check_stride)
{
  NoReturnRays out;
  const size_t rows = cloud.height, cols = cloud.width;
  if (rows < 2 || cols < 2) {return out;}
  bool has_xyz[3] = {false, false, false};
  for (const auto & f : cloud.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {continue;}
    if (f.name == "x") {has_xyz[0] = true;}
    if (f.name == "y") {has_xyz[1] = true;}
    if (f.name == "z") {has_xyz[2] = true;}
  }
  if (!has_xyz[0] || !has_xyz[1] || !has_xyz[2]) {return out;}

  // A component below this much of the unit direction says nothing about the sign.
  constexpr double kSignific = 0.05;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  size_t returns = 0;
  for (size_t i = 0; x != x.end() && i < rows * cols; ++x, ++y, ++z, ++i) {
    const double p[3] = {*x, *y, *z};
    const bool finite = std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
    if (finite) {
      if (check_stride > 0 && returns++ % check_stride == 0) {
        const Eigen::Vector3d v(p[0], p[1], p[2]);
        const double n = v.norm();
        if (n > 1e-6) {
          const Eigen::Vector3d d = rayDirection(g, rows, cols, i / cols, i % cols);
          const double err = std::acos(std::clamp(v.dot(d) / n, -1.0, 1.0));
          out.max_error = std::max(out.max_error, err);
          ++out.checked;
        }
      }
      continue;
    }
    const Eigen::Vector3d d = rayDirection(g, rows, cols, i / cols, i % cols);
    // Only the components the direction is clearly signed in count (inf times a component
    // near 0 may come out NaN or with either sign).
    int agree = 0, disagree = 0;
    bool unclear = false;
    for (int k = 0; k < 3; ++k) {
      if (std::abs(d[k]) < kSignific) {continue;}
      if (!std::isinf(p[k])) {unclear = true; break;}
      ((p[k] > 0.0) == (d[k] > 0.0) ? agree : disagree) += 1;
    }
    if (unclear) {
      ++out.unknown;
      continue;
    }
    if (agree > 0 && disagree == 0) {
      out.far.push_back(d);
    } else if (disagree > 0 && agree == 0) {
      ++out.near;
    } else {
      ++out.unknown;
    }
  }
  return out;
}

}  // namespace uav_map_server
