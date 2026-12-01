cmake_minimum_required(VERSION 3.20)
project(uav_behavior_server)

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
find_package(uav_nav_core REQUIRED)
find_package(uav_nav_msgs REQUIRED)

# Climb and back-up geometry, without ROS (unit tested on its own).
add_library(behaviors SHARED src/behaviors.cpp)
target_include_directories(behaviors PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(behaviors PUBLIC uav_nav_core::uav_nav_core)

add_library(${PROJECT_NAME} SHARED src/behavior_server.cpp)
target_link_libraries(${PROJECT_NAME}
  behaviors
  uav_nav_core::uav_nav_core
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${uav_nav_msgs_TARGETS}
  diagnostic_updater::diagnostic_updater
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "uav_behavior_server::BehaviorServer"
  EXECUTABLE behavior_server
)

install(TARGETS behaviors ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_behaviors test/test_behaviors.cpp)
  target_link_libraries(test_behaviors behaviors)
  ament_add_gtest(test_behavior_server test/test_behavior_server.cpp TIMEOUT 60)
  target_link_libraries(test_behavior_server ${PROJECT_NAME})
endif()

ament_package()
