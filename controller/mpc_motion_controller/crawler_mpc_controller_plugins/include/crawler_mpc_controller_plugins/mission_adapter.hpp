// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>
#include <crawler_msgs/msg/crawler_mission.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "crawler_mpc_controller/core/mission.hpp"
#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller_plugins
{

crawler_mpc_controller::core::State stateFromOdometry(const nav_msgs::msg::Odometry& odometry);

crawler_mpc_controller::core::Input inputFromOdometry(const nav_msgs::msg::Odometry& odometry);

std::vector<crawler_mpc_controller::core::MissionTarget>missionFromMessage(const crawler_msgs::msg::CrawlerMission& mission);

}  // namespace crawler_mpc_controller_plugins
