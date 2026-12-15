# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.16)
project(scn_planning VERSION 0.1.0 LANGUAGES CXX)

option(SCN_GEOMETRY_ONLY "Build the standalone geometric core without ROS 2" OFF)
add_library(scn_coverage_geometry STATIC src/geometry.cpp src/coverage_lanes.cpp)
set_target_properties(scn_coverage_geometry PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(scn_coverage_geometry PUBLIC cxx_std_20)
target_include_directories(scn_coverage_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

if(SCN_GEOMETRY_ONLY)
  include(CTest)
  if(BUILD_TESTING)
    add_subdirectory(test)
  endif()
  return()
endif()

find_package(ament_cmake REQUIRED)
find_package(block_plugin_engine REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(scn_msgs REQUIRED)

add_library(${PROJECT_NAME}_plugins SHARED
  src/coverage_lanes_block.cpp
  src/coverage_lanes_plan.cpp
  src/cleaning_planner_block.cpp
  src/cleaning_planner_plan.cpp)
target_link_libraries(${PROJECT_NAME}_plugins scn_coverage_geometry)
ament_target_dependencies(${PROJECT_NAME}_plugins
  block_plugin_engine pluginlib geometry_msgs std_msgs scn_msgs)
pluginlib_export_plugin_description_file(block_plugin_engine plugins.xml)
install(TARGETS ${PROJECT_NAME}_plugins LIBRARY DESTINATION lib)
install(TARGETS scn_coverage_geometry EXPORT export_scn_coverage_geometry ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_scn_coverage_geometry HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(test)
endif()
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
