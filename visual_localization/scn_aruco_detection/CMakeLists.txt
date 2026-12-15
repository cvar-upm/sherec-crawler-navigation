# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(scn_aruco_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(aruco_detector src/aruco_detector.cpp src/utils.cpp)
target_compile_features(aruco_detector PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(aruco_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(
  aruco_detector
  OpenCV
  # tf2
  # tf2_geometry_msgs
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(aruco_detector PRIVATE "SCN_ARUCO_DETECTION_REMOVE_BUILDING_LIBRARY")

add_executable(calibrate src/calibrate.cpp)
target_include_directories(calibrate PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(calibrate PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  calibrate
  OpenCV
)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS
    aruco_detector
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS
    calibrate
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)

  # Disable temporally format checking
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify)

  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(
  include
)
ament_export_libraries(
  aruco_detector
)
ament_export_targets(
  export_${PROJECT_NAME}
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
