# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

cmake_minimum_required(VERSION 3.8)
project(scn_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CrawlerAcceleration.msg"
  "msg/CrawlerAngularVelocity.msg"
  "msg/CrawlerInclination.msg"
  "msg/CrawlerMotor.msg"
  "msg/CrawlerStatus.msg"
  "msg/CrawlerTarget.msg"
  "msg/CrawlerMission.msg"
  "msg/CoverageRequest.msg"
  "msg/CoverageLane.msg"
  "msg/CoverageLanesResult.msg"
  DEPENDENCIES builtin_interfaces
  DEPENDENCIES std_msgs
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
