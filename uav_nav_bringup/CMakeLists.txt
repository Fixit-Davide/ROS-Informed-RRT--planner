cmake_minimum_required(VERSION 3.20)
project(uav_nav_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros_gz_bridge REQUIRED)

# Gazebo -> ROS sensor bridge that does not abort at shutdown (SITL).
add_executable(gz_sensor_bridge src/gz_sensor_bridge.cpp)
target_compile_features(gz_sensor_bridge PRIVATE cxx_std_17)
target_link_libraries(gz_sensor_bridge rclcpp::rclcpp ros_gz_bridge::ros_gz_bridge)
install(TARGETS gz_sensor_bridge DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY sim DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)

ament_package()
