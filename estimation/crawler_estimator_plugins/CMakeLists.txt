# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(crawler_estimator_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(block_plugin_engine REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crawler_estimator_core REQUIRED)
find_package(scn_msgs REQUIRED)
find_package(crawler_estimator_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/state_estimator_block.cpp
  src/estimator_path_block.cpp
  src/estimator_tf_block.cpp
  src/motor_status_window_input_block.cpp
)

target_compile_features(
  ${PROJECT_NAME}
  PUBLIC cxx_std_20
)

ament_target_dependencies(
  ${PROJECT_NAME}
  PUBLIC
    block_plugin_engine
    pluginlib
    crawler_estimator_core
    scn_msgs
    crawler_estimator_msgs
    rclcpp
    nav_msgs
    geometry_msgs
    tf2_msgs
    builtin_interfaces
    ament_index_cpp
)

pluginlib_export_plugin_description_file(block_plugin_engine plugins.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
