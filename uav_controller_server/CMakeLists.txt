cmake_minimum_required(VERSION 3.20)
project(uav_controller_server)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_srvs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)   # PX4 ROS 2 Interface Library: px4.interface external_mode
find_package(Eigen3 REQUIRED)
find_package(uav_nav_core REQUIRED)
find_package(uav_nav_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/controller_server.cpp
  src/dodge.cpp
  src/safety_filter.cpp
  src/px4_link.cpp
  src/px4_mode.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}
  uav_nav_core::uav_nav_core
  ${uav_nav_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  diagnostic_updater::diagnostic_updater
  ${nav_msgs_TARGETS}
  pluginlib::pluginlib
  ${std_srvs_TARGETS}
  ${px4_msgs_TARGETS}
  px4_ros2_cpp::px4_ros2_cpp
  Eigen3::Eigen
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "uav_controller_server::ControllerServer"
  EXECUTABLE controller_server
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_px4_link test/test_px4_link.cpp)
  target_link_libraries(test_px4_link ${PROJECT_NAME})
  ament_add_gtest(test_safety_filter test/test_safety_filter.cpp)
  target_link_libraries(test_safety_filter ${PROJECT_NAME})
  ament_add_gtest(test_dodge test/test_dodge.cpp)
  target_link_libraries(test_dodge ${PROJECT_NAME})
endif()

ament_package()
