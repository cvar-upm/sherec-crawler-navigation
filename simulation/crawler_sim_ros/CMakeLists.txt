# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.16)
project(crawler_sim_ros)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(crawler_sim_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(crawler_sim_msgs REQUIRED)
find_package(scn_msgs REQUIRED)

add_executable(crawler_sim_node src/sim_node.cpp)
target_include_directories(crawler_sim_node PRIVATE include)
target_link_libraries(crawler_sim_node crawler_sim_core::crawler_sim_core)
target_compile_definitions(crawler_sim_node PRIVATE
  CRAWLER_SIM_CORE_CONFIG_DIR="${crawler_sim_core_CONFIG_DIR}")
ament_target_dependencies(crawler_sim_node rclcpp rosgraph_msgs geometry_msgs nav_msgs std_msgs std_srvs
  visualization_msgs tf2_ros crawler_sim_msgs scn_msgs)

add_executable(crawler_goal_follower src/goal_follower.cpp)
target_include_directories(crawler_goal_follower PRIVATE include)
ament_target_dependencies(crawler_goal_follower rclcpp geometry_msgs nav_msgs)

install(TARGETS crawler_sim_node crawler_goal_follower DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Closed-loop test of the goal controller against the (ROS-free) simulation core.
  ament_add_gtest(test_goal_controller test/test_goal_controller.cpp)
  target_include_directories(test_goal_controller PRIVATE include)
  target_link_libraries(test_goal_controller crawler_sim_core::crawler_sim_core)
  target_compile_definitions(test_goal_controller PRIVATE
    CRAWLER_SIM_CORE_CONFIG_DIR="${crawler_sim_core_CONFIG_DIR}")
  # The real robot's twist -> motor rpm conversion (CrawlerSenderBlock).
  ament_add_gtest(test_gateway_command test/test_gateway_command.cpp)
  target_include_directories(test_gateway_command PRIVATE include)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
