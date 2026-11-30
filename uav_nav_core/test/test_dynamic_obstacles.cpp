// Moving-object boxes reach down to the ground unless the object is floating.
#include <gtest/gtest.h>

#include <vector>

#include "uav_nav_core/dynamic_obstacles.hpp"

using uav_nav_core::DynamicObstacle;

TEST(SweptBoxes, ReachTheGroundUnlessFloating)
{
  DynamicObstacle o;
  o.position = {5.0, 0.0, 2.2};
  o.velocity = {0.0, 1.0, 0.0};
  o.size = {0.6, 0.6, 0.6};
  auto boxes = uav_nav_core::sweptBoxes({o}, 0.0, 2.0, 0.1, 0.0);
  ASSERT_EQ(boxes.size(), 1u);
  EXPECT_DOUBLE_EQ(boxes[0].min().z(), 0.0);
  EXPECT_NEAR(boxes[0].max().y(), 2.4, 1e-9);  // swept 2 m along y, + 0.3 + 0.1
  o.floating = true;
  boxes = uav_nav_core::sweptBoxes({o}, 0.0, 2.0, 0.1, 0.0);
  EXPECT_NEAR(boxes[0].min().z(), 1.8, 1e-9);  // 2.2 - 0.3 - 0.1
  EXPECT_NEAR(boxes[0].max().z(), 2.6, 1e-9);
}
