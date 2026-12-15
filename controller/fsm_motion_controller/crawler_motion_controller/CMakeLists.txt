# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.16)
project(crawler_motion_controller)

find_package(ament_cmake REQUIRED)
find_package(block_plugin_engine REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(scn_msgs REQUIRED)

add_library(${PROJECT_NAME}_plugins SHARED
  src/motion_controller_block.cpp
  src/details/mode.cpp
  src/details/transition.cpp
  src/details/helpers.cpp
  src/details/context.cpp
  src/details/fsm.cpp
  src/details/lambda_guard.cpp
  src/details/idle_mode.cpp
  src/details/start_mode.cpp
  src/details/rotate_mode.cpp
  src/details/target_mode.cpp
  src/details/line_mode.cpp
  src/details/terminal_mode.cpp
  src/details/pass_mode.cpp
  src/details/stop_mode.cpp
  src/details/emergency_mode.cpp
)
target_compile_features(${PROJECT_NAME}_plugins PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME}_plugins PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(${PROJECT_NAME}_plugins
  block_plugin_engine pluginlib geometry_msgs nav_msgs std_msgs scn_msgs)

pluginlib_export_plugin_description_file(block_plugin_engine plugins.xml)
install(TARGETS ${PROJECT_NAME}_plugins LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
