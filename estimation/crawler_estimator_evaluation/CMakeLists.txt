# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(crawler_estimator_evaluation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(crawler_estimator_core REQUIRED)
find_package(yaml-cpp REQUIRED)

# Offline replay of simulator CSV runs through the estimator pipeline.
add_executable(crawler_estimator_replay apps/replay.cpp)
target_compile_features(crawler_estimator_replay PRIVATE cxx_std_17)
target_link_libraries(crawler_estimator_replay crawler_estimator_core::crawler_estimator_core yaml-cpp)
install(TARGETS crawler_estimator_replay RUNTIME DESTINATION bin)

# Offline estimate of a rosbag with the scn_msgs observations (real robot or simulator).
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(scn_msgs REQUIRED)
add_executable(crawler_estimator_bag apps/bag_estimate.cpp)
target_compile_features(crawler_estimator_bag PRIVATE cxx_std_17)
target_link_libraries(crawler_estimator_bag crawler_estimator_core::crawler_estimator_core yaml-cpp)
ament_target_dependencies(crawler_estimator_bag rclcpp rosbag2_cpp scn_msgs)
install(TARGETS crawler_estimator_bag RUNTIME DESTINATION bin)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/evaluate_offline.py scripts/make_delay_pdf.py scripts/calibrate_timing_model.py
           scripts/estimate_bag.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES scripts/slip_evaluation.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
