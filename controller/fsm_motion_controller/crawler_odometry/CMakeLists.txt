# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.16)
project(crawler_odometry)

find_package(ament_cmake REQUIRED)
find_package(block_plugin_engine REQUIRED)
find_package(pluginlib REQUIRED)
find_package(scn_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(${PROJECT_NAME}_plugins SHARED
  src/geometric_odometry_block.cpp
  src/inertial_odometry_block.cpp
  src/details/inertial_integrator.cpp
  src/details/geometric_integrator.cpp
)
target_compile_features(${PROJECT_NAME}_plugins PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME}_plugins PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(${PROJECT_NAME}_plugins
  block_plugin_engine pluginlib scn_msgs nav_msgs)

pluginlib_export_plugin_description_file(block_plugin_engine plugins.xml)
install(TARGETS ${PROJECT_NAME}_plugins LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_geometric_integrator
    test/test_geometry.cpp
    src/details/geometric_integrator.cpp)
  ament_add_gtest(test_inertial_integrator
    test/test_inertial.cpp
    src/details/inertial_integrator.cpp
    src/details/geometric_integrator.cpp)
  target_compile_features(test_inertial_integrator PUBLIC cxx_std_20)
  target_include_directories(test_inertial_integrator PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_compile_features(test_geometric_integrator PUBLIC cxx_std_20)
  target_include_directories(test_geometric_integrator PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
