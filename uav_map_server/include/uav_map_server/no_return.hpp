// Rays of a spinning lidar that returned nothing, recovered from its organized point cloud.
//
// A lidar cloud with one row per channel and one column per firing (Gazebo's gpu_lidar, a
// Velodyne or Ouster driver keeping the organized layout) still holds a point for every ray.
// REP 117 marks a ray without a return by its range: +inf when nothing was within the maximum
// range, -inf when something was closer than the minimum range. Gazebo writes that range times
// the ray's direction, so each of x, y, z is +-inf with the sign of the direction for "too
// far" and the opposite sign for "too close". NaN carries no such information.
//
// The direction of each ray follows from its row and column and the lidar's field of view:
// elevation from vertical_min (row 0) to vertical_max (last row), azimuth from horizontal_min
// (column 0) to horizontal_max (last column), evenly spaced. The rays that did return are
// used to check that geometry on every scan.
#ifndef UAV_MAP_SERVER__NO_RETURN_HPP_
#define UAV_MAP_SERVER__NO_RETURN_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace uav_map_server
{

struct LidarGeometry
{
  double horizontal_min{-3.14159265358979}, horizontal_max{3.14159265358979};  // [rad]
  double vertical_min{-0.2618}, vertical_max{0.2618};                          // [rad]
};

struct NoReturnRays
{
  std::vector<Eigen::Vector3d> far;  // unit directions (cloud frame) of the "too far" rays
  size_t near{0};      // rays with something closer than the minimum range (not cleared)
  size_t unknown{0};   // non-finite points that tell nothing (NaN, signs that disagree)
  size_t checked{0};   // returns compared with the geometry
  double max_error{0.0};  // [rad] largest angle between a return and its row/column ray
};

// Unit direction of the ray in `row`, `col` of a `rows` x `cols` cloud.
Eigen::Vector3d rayDirection(
  const LidarGeometry & g, size_t rows, size_t cols, size_t row, size_t col);

// The rays of an organized cloud (height > 1) that returned nothing. Every `check_stride`-th
// return is compared with the direction its row and column give (max_error). An unorganized
// cloud, or one without float32 x, y, z, gives nothing.
NoReturnRays findNoReturnRays(
  const sensor_msgs::msg::PointCloud2 & cloud, const LidarGeometry & g, size_t check_stride = 16);

}  // namespace uav_map_server

#endif  // UAV_MAP_SERVER__NO_RETURN_HPP_
