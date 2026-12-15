# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(scn_mpc_controller_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(block_plugin_engine REQUIRED)
find_package(pluginlib REQUIRED)
find_package(scn_mpc_controller REQUIRED)
find_package(scn_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(crawler_mpc_adapters SHARED
  src/mission_adapter.cpp
  src/controller_configuration.cpp
)

target_compile_features(crawler_mpc_adapters
  PUBLIC cxx_std_17
)

target_include_directories(crawler_mpc_adapters PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

ament_target_dependencies(crawler_mpc_adapters
  scn_mpc_controller
  scn_msgs
  nav_msgs
  geometry_msgs
)

target_link_libraries(crawler_mpc_adapters
  yaml-cpp
)

add_library(scn_mpc_controller_block SHARED
  src/mpc_controller_block.cpp
)

target_compile_features(scn_mpc_controller_block
  PUBLIC cxx_std_20
)

target_include_directories(scn_mpc_controller_block PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

ament_target_dependencies(scn_mpc_controller_block
  block_plugin_engine
  pluginlib
  scn_mpc_controller
  scn_msgs
  nav_msgs
  geometry_msgs
  std_msgs
)

target_link_libraries(scn_mpc_controller_block
  crawler_mpc_adapters
)

pluginlib_export_plugin_description_file(
  block_plugin_engine
  plugins.xml
)

install(
  TARGETS
    crawler_mpc_adapters
    scn_mpc_controller_block
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  FILES test/test_truth_ideal_reach.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(
    test_mission_adapter
    test/test_mission_adapter.cpp
  )

  target_include_directories(test_mission_adapter PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

  target_link_libraries(
    test_mission_adapter
    crawler_mpc_adapters
  )

  ament_add_gtest(
    test_controller_configuration
    test/test_controller_configuration.cpp
  )

  target_include_directories(test_controller_configuration PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

  target_link_libraries(
    test_controller_configuration
    crawler_mpc_adapters
  )

  target_compile_definitions(
    test_controller_configuration
    PRIVATE
      MPC_TEST_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mpc_controller.yaml"
  )

  ament_add_gtest(
    test_mpc_controller_block
    test/test_mpc_controller_block.cpp
  )

  target_include_directories(test_mpc_controller_block PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

  target_link_libraries(
    test_mpc_controller_block
    scn_mpc_controller_block
  )

  ament_target_dependencies(
    test_mpc_controller_block
    block_plugin_engine
  )

  target_compile_definitions(
    test_mpc_controller_block
    PRIVATE
      MPC_TEST_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/mpc_controller.yaml"
  )
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
