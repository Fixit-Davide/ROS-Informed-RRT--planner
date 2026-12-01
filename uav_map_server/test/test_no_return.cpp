// Rays without a return in an organized lidar cloud, encoded as Gazebo's gpu_lidar does:
// range (+inf too far, -inf too close) times the ray's direction.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "uav_map_server/no_return.hpp"

using uav_map_server::findNoReturnRays;
using uav_map_server::LidarGeometry;
using uav_map_server::rayDirection;

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr size_t kRows = 16, kCols = 450;

// What each ray of the test cloud returns: a range, +-inf, or NaN.
sensor_msgs::msg::PointCloud2 cloud(const LidarGeometry & g, double (*range)(size_t, size_t))
{
  sensor_msgs::msg::PointCloud2 c;
  c.header.frame_id = "lidar_link";
  sensor_msgs::PointCloud2Modifier mod(c);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(kRows * kCols);
  c.height = kRows;
  c.width = kCols;
  c.row_step = c.point_step * kCols;
  sensor_msgs::PointCloud2Iterator<float> x(c, "x"), y(c, "y"), z(c, "z");
  for (size_t r = 0; r < kRows; ++r) {
    for (size_t col = 0; col < kCols; ++col, ++x, ++y, ++z) {
      const double rr = range(r, col);
      const Eigen::Vector3d d = rayDirection(g, kRows, kCols, r, col);
      *x = static_cast<float>(rr * d.x());
      *y = static_cast<float>(rr * d.y());
      *z = static_cast<float>(rr * d.z());
    }
  }
  return c;
}

}  // namespace

TEST(NoReturn, RayDirectionsSpanTheFieldOfView)
{
  const LidarGeometry g;
  // Gazebo: row 0 is the lowest channel, column 0 looks backwards (-180 deg).
  const Eigen::Vector3d first = rayDirection(g, kRows, kCols, 0, 0);
  EXPECT_NEAR(std::asin(first.z()), -0.2618, 1e-9);
  EXPECT_NEAR(std::atan2(first.y(), first.x()), -M_PI, 1e-6);
  const Eigen::Vector3d mid = rayDirection(g, kRows, kCols, 7, 225);
  EXPECT_NEAR(std::asin(mid.z()) * 180.0 / M_PI, -1.0, 1e-3);   // measured in SITL
  EXPECT_NEAR(std::atan2(mid.y(), mid.x()) * 180.0 / M_PI, 0.40, 0.01);
  EXPECT_NEAR(mid.norm(), 1.0, 1e-12);
}

TEST(NoReturn, TooFarRaysAreFoundTooCloseAndNanAreNot)
{
  const LidarGeometry g;
  // Upper rows: sky (too far). Rows 0-1: something below the minimum range. Row 2: NaN.
  // The rest returns at 5 m.
  const auto c = cloud(g, [](size_t r, size_t) {
      if (r >= 10) {return kInf;}
      if (r <= 1) {return -kInf;}
      if (r == 2) {return std::numeric_limits<double>::quiet_NaN();}
      return 5.0;
    });
  const auto rays = findNoReturnRays(c, g);
  EXPECT_EQ(rays.far.size(), 6 * kCols);
  EXPECT_EQ(rays.near, 2 * kCols);
  EXPECT_EQ(rays.unknown, kCols);
  EXPECT_GT(rays.checked, 0u);
  EXPECT_LT(rays.max_error, 1e-5);
  for (const auto & d : rays.far) {EXPECT_GT(d.z(), 0.0);}  // all from the upper rows
}

TEST(NoReturn, AWrongFieldOfViewShowsInTheCheck)
{
  const LidarGeometry g;
  const auto c = cloud(g, [](size_t r, size_t) {return r >= 10 ? kInf : 5.0;});
  LidarGeometry wrong = g;
  wrong.vertical_min = -0.5;  // a 32-channel lidar's numbers
  wrong.vertical_max = 0.3;
  EXPECT_GT(findNoReturnRays(c, wrong).max_error, 0.035);
}

TEST(NoReturn, AnUnorganizedCloudGivesNothing)
{
  const LidarGeometry g;
  auto c = cloud(g, [](size_t, size_t) {return kInf;});
  c.width = c.width * c.height;
  c.height = 1;
  EXPECT_TRUE(findNoReturnRays(c, g).far.empty());
}
