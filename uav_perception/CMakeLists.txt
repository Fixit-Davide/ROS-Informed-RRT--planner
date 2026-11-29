cmake_minimum_required(VERSION 3.20)
project(uav_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uav_nav_core REQUIRED)
find_package(uav_nav_msgs REQUIRED)

# The tracker itself, without ROS (unit tested on its own).
add_library(obstacle_tracker SHARED src/obstacle_tracker.cpp)
target_include_directories(obstacle_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(obstacle_tracker PUBLIC uav_nav_core::uav_nav_core)

add_library(${PROJECT_NAME} SHARED src/perception_node.cpp)
target_link_libraries(${PROJECT_NAME}
  obstacle_tracker
  uav_nav_core::uav_nav_core
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${uav_nav_msgs_TARGETS}
  diagnostic_updater::diagnostic_updater
  message_filters::message_filters
  tf2::tf2
  tf2_ros::tf2_ros
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "uav_perception::PerceptionNode"
  EXECUTABLE perception
)

install(TARGETS obstacle_tracker ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_obstacle_tracker test/test_obstacle_tracker.cpp)
  target_link_libraries(test_obstacle_tracker obstacle_tracker)
endif()

ament_package()
