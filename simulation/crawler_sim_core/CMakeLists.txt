# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.16)
project(crawler_sim_core VERSION 0.1.0 LANGUAGES CXX)

# Pure C++ library: no ROS dependency, so batch simulations run anywhere and deterministically.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)

add_library(crawler_sim_core
  src/crawler_model.cpp
  src/physics.cpp
  src/can_bus.cpp
  src/gateway.cpp
  src/devices.cpp
  src/simulation.cpp
  src/config.cpp
  src/csv_sink.cpp
)
target_include_directories(crawler_sim_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(crawler_sim_core PUBLIC Eigen3::Eigen PRIVATE yaml-cpp)
target_compile_options(crawler_sim_core PRIVATE -Wall -Wextra)

include(GNUInstallDirs)
install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})
set(CONFIG_INSTALL_DIR ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/config)

add_executable(crawler_sim_cli apps/crawler_sim_cli.cpp)
target_link_libraries(crawler_sim_cli PRIVATE crawler_sim_core)
target_compile_options(crawler_sim_cli PRIVATE -Wall -Wextra)
target_compile_definitions(crawler_sim_cli PRIVATE
  CRAWLER_SIM_DEFAULT_CONFIG="${CMAKE_INSTALL_PREFIX}/${CONFIG_INSTALL_DIR}/default.yaml")

install(TARGETS crawler_sim_core EXPORT crawler_sim_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS crawler_sim_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY config/ DESTINATION ${CONFIG_INSTALL_DIR})
install(EXPORT crawler_sim_coreTargets
  NAMESPACE crawler_sim_core::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/cmake)

include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/crawler_sim_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/crawler_sim_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/cmake)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/crawler_sim_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/crawler_sim_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/crawler_sim_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/cmake)

option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  enable_testing()
  add_executable(crawler_sim_core_test
    test/test_config.cpp
    test/test_dynamics.cpp
    test/test_timing.cpp)
  target_link_libraries(crawler_sim_core_test PRIVATE crawler_sim_core yaml-cpp GTest::gtest_main)
  target_compile_options(crawler_sim_core_test PRIVATE -Wall -Wextra)
  target_compile_definitions(crawler_sim_core_test PRIVATE
    CRAWLER_SIM_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  include(GoogleTest)
  gtest_discover_tests(crawler_sim_core_test)
endif()
