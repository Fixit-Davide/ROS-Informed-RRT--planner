#include <vector>

#include <gtest/gtest.h>

#include "uav_nav_core/arc_length_path.hpp"

using uav_nav_core::ArcLengthPath;
using Eigen::Vector3d;

TEST(ArcLengthPath, ArcLengthPositionTangent)
{
  const ArcLengthPath p({{0, 0, 0}, {3, 0, 0}, {3, 4, 0}});
  EXPECT_DOUBLE_EQ(p.length(), 7.0);
  EXPECT_TRUE(p.position(1.5).isApprox(Vector3d(1.5, 0, 0)));
  EXPECT_TRUE(p.position(5.0).isApprox(Vector3d(3, 2, 0)));
  EXPECT_TRUE(p.position(-1.0).isApprox(Vector3d(0, 0, 0)));
  EXPECT_TRUE(p.position(99.0).isApprox(Vector3d(3, 4, 0)));
  EXPECT_TRUE(p.tangent(1.0).isApprox(Vector3d::UnitX()));
  EXPECT_TRUE(p.tangent(4.0).isApprox(Vector3d::UnitY()));
  EXPECT_EQ(p.segmentIndex(3.5), 1u);
  EXPECT_DOUBLE_EQ(p.vertexArcLength(1), 3.0);
}

TEST(ArcLengthPath, DropsRepeatedPointsAndDegenerates)
{
  EXPECT_TRUE(ArcLengthPath({{1, 1, 1}, {1, 1, 1}}).empty());
  EXPECT_TRUE(ArcLengthPath(std::vector<Vector3d>{}).empty());
  const ArcLengthPath p({{0, 0, 0}, {0, 0, 0}, {1, 0, 0}});
  ASSERT_FALSE(p.empty());
  EXPECT_EQ(p.points().size(), 2u);
}

TEST(ArcLengthPath, ProjectAndSlice)
{
  const ArcLengthPath p({{0, 0, 0}, {4, 0, 0}, {4, 4, 0}});
  EXPECT_NEAR(p.project({2.0, 1.0, 0.0}), 2.0, 1e-9);
  EXPECT_NEAR(p.project({5.0, 3.0, 0.0}), 7.0, 1e-9);
  const auto part = p.slice(2.0, 6.0);
  ASSERT_EQ(part.size(), 3u);
  EXPECT_TRUE(part[0].isApprox(Vector3d(2, 0, 0)));
  EXPECT_TRUE(part[1].isApprox(Vector3d(4, 0, 0)));
  EXPECT_TRUE(part[2].isApprox(Vector3d(4, 2, 0)));
}
