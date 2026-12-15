// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include <yaml-cpp/yaml.h>

#include "crawler_mpc_controller_plugins/controller_configuration.hpp"

namespace plugin = crawler_mpc_controller_plugins;

namespace
{

YAML::Node loadConfiguration()
{
    const YAML::Node root =
        YAML::LoadFile(MPC_TEST_CONFIG_FILE);

    return YAML::Clone(
        root["blocks"][0]["config"]);
}

}  // namespace

TEST(ControllerConfiguration, LoadsShippedConfiguration)
{
    const auto configuration =
        plugin::parseMpcControllerConfiguration(
            loadConfiguration());

    EXPECT_DOUBLE_EQ(
        configuration.control.dt, 0.1);

    EXPECT_EQ(
        configuration.control.horizon_steps, 20U);

    EXPECT_DOUBLE_EQ(
        configuration.control
            .tracking_weights.state_cost(1, 1),
        200.0);

    EXPECT_DOUBLE_EQ(
        configuration.control
            .rotation_weights.state_cost(2, 2),
        20.0);

    EXPECT_DOUBLE_EQ(
        configuration.control
            .tracking_limits.maximum_linear_velocity,
        0.08);
}

TEST(ControllerConfiguration, RejectsNegativeTimeStep)
{
    YAML::Node config = loadConfiguration();
    config["control"]["dt"] = -0.1;

    EXPECT_THROW(
        plugin::parseMpcControllerConfiguration(config),
        std::runtime_error);
}

TEST(ControllerConfiguration, RejectsWrongWeightSize)
{
    YAML::Node config = loadConfiguration();

    config["weights"]["tracking"]["state_cost"] =
        YAML::Load("[1.0, 2.0]");

    EXPECT_THROW(
        plugin::parseMpcControllerConfiguration(config),
        std::runtime_error);
}

TEST(ControllerConfiguration, RejectsDuplicateBlackboardNames)
{
    YAML::Node config = loadConfiguration();

    config["blackboard_output"] =
        config["blackboard_input"].as<std::string>();

    EXPECT_THROW(
        plugin::parseMpcControllerConfiguration(config),
        std::runtime_error);
}
