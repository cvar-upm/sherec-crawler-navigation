# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(crawler_mpc_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

add_library(crawler_mpc_core SHARED
  src/core/model.cpp
  src/core/reference.cpp
  src/core/finite_horizon_lqr.cpp
  src/core/controller.cpp
  src/core/incremental_model.cpp
  src/core/incremental_lqr.cpp
  src/core/condensed_qp.cpp
  src/core/box_qp_solver.cpp
  src/core/mission.cpp
  src/core/mission_reference.cpp
  src/core/mission_supervisor.cpp
  src/core/rotation_reference.cpp
  src/core/mission_executor.cpp
  src/core/mission_control.cpp
  )

target_compile_features(crawler_mpc_core PUBLIC
  cxx_std_17)

target_include_directories(crawler_mpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(crawler_mpc_core
  PUBLIC Eigen3::Eigen)

install(
  TARGETS crawler_mpc_core
  EXPORT export_crawler_mpc_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_targets(
  export_crawler_mpc_core
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(Eigen3)

ament_export_include_directories(include)
ament_export_libraries(crawler_mpc_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  set(MPC_TESTS
    test_model
    test_reference
    test_finite_horizon_lqr
    test_controller
    test_closed_loop
    test_incremental_model
    test_incremental_lqr
    test_command_smoothing
    test_condensed_qp
    test_box_qp_solver
    test_mission
    test_mission_reference
    test_mission_supervisor
    test_rotation_reference
    test_rotation_closed_loop
    test_mission_executor
    test_mission_control
    test_mission_control_closed_loop
  )

  foreach(test_name IN LISTS MPC_TESTS)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} crawler_mpc_core)
  endforeach()
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
