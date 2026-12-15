// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>
#include <scn_msgs/msg/crawler_mission.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "scn_mpc_controller/core/mission.hpp"
#include "scn_mpc_controller/core/types.hpp"

namespace scn_mpc_controller_plugins
{

scn_mpc_controller::core::State stateFromOdometry(const nav_msgs::msg::Odometry& odometry);

scn_mpc_controller::core::Input inputFromOdometry(const nav_msgs::msg::Odometry& odometry);

std::vector<scn_mpc_controller::core::MissionTarget>missionFromMessage(const scn_msgs::msg::CrawlerMission& mission);

}  // namespace scn_mpc_controller_plugins
