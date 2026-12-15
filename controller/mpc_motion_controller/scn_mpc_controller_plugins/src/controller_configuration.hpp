// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <string>
#include <yaml-cpp/yaml.h>

#include "scn_mpc_controller/core/mission_control.hpp"

namespace scn_mpc_controller_plugins
{

struct MpcControllerConfiguration
{
    std::string mission_input;
    std::string odometry_input;
    std::string command_output;
    std::string tool_state_output;

    double max_odometry_age{0.25};

    scn_mpc_controller::core::MissionControlParameters control;
};

MpcControllerConfiguration parseMpcControllerConfiguration(const YAML::Node& config);

}  // namespace scn_mpc_controller_plugins
