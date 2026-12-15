// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>
#include <block_plugin_engine/typed_blackboard.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <thread>
#include <limits>

#include <crawler_msgs/msg/crawler_mission.hpp>
#include <crawler_msgs/msg/crawler_target.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "crawler_mpc_controller_plugins/mpc_controller_block.hpp"

namespace plugin = crawler_mpc_controller_plugins;

namespace
{

YAML::Node loadConfiguration(const std::string& suffix)
{
    const YAML::Node root =
        YAML::LoadFile(MPC_TEST_CONFIG_FILE);

    YAML::Node config =
        YAML::Clone(root["blocks"][0]["config"]);

    config["blackboard_input"] =
        "test_mpc_mission_" + suffix;

    config["blackboard_odometry_input"] =
        "test_mpc_odometry_" + suffix;

    config["blackboard_output"] =
        "test_mpc_command_" + suffix;

    config["blackboard_cutting_output"] =
        "test_mpc_cutting_" + suffix;

    return config;
}

}  // namespace

TEST(MpcControllerBlock, PublishesSafeOutputDuringLifecycle)
{
    const YAML::Node config = loadConfiguration("lifecycle");

    plugin::MpcControllerBlock block;

    ASSERT_EQ(
        block.configure(config),
        bpe::BlockResult::SUCCESS);

    bpe::TypedConsumer<geometry_msgs::msg::Twist>
        command_reader;

    bpe::TypedConsumer<std_msgs::msg::Bool>
        cutting_reader;

    command_reader.bind("test_mpc_command_lifecycle");
    cutting_reader.bind("test_mpc_cutting_lifecycle");

    EXPECT_EQ(
        block.start(),
        bpe::BlockResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_DOUBLE_EQ(
            command.value().linear.x, 0.0);

        EXPECT_DOUBLE_EQ(
            command.value().angular.z, 0.0);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());

        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    EXPECT_TRUE(command_reader.read_access().has_new_value());
    EXPECT_TRUE(cutting_reader.read_access().has_new_value());

    EXPECT_EQ(
        block.stop(),
        bpe::BlockResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_DOUBLE_EQ(
            command.value().linear.x, 0.0);

        EXPECT_DOUBLE_EQ(
            command.value().angular.z, 0.0);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());

        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.cleanup(),
        bpe::BlockResult::SUCCESS);
}

TEST(MpcControllerBlock, RunsMissionFromOdometry)
{
    using CrawlerTarget =
        crawler_msgs::msg::CrawlerTarget;

    const YAML::Node config =
        loadConfiguration("control");

    bpe::TypedProducer<nav_msgs::msg::Odometry>
        odometry_writer;

    bpe::TypedProducer<crawler_msgs::msg::CrawlerMission>
        mission_writer;

    bpe::TypedConsumer<geometry_msgs::msg::Twist>
        command_reader;

    bpe::TypedConsumer<std_msgs::msg::Bool>
        cutting_reader;

    odometry_writer.bind(
        "test_mpc_odometry_control");

    mission_writer.bind(
        "test_mpc_mission_control");

    command_reader.bind(
        "test_mpc_command_control");

    cutting_reader.bind(
        "test_mpc_cutting_control");

    plugin::MpcControllerBlock block;

    ASSERT_EQ(
        block.configure(config),
        bpe::BlockResult::SUCCESS);

    ASSERT_EQ(
        block.start(),
        bpe::BlockResult::SUCCESS);

    {
        auto output =
            odometry_writer.write_access();

        auto& odometry = output.value();
        odometry = nav_msgs::msg::Odometry{};

        odometry.pose.pose.orientation.w = 1.0;
        odometry.twist.twist.linear.x = 0.0;
        odometry.twist.twist.angular.z = 0.0;
    }

    {
        auto output =
            mission_writer.write_access();

        auto& mission = output.value();
        mission = crawler_msgs::msg::CrawlerMission{};

        crawler_msgs::msg::CrawlerTarget target;
        target.pose.position.x = 0.5;
        target.pose.position.y = 0.0;
        target.pose.orientation.w = 1.0;
        target.mode = CrawlerTarget::REACH;

        mission.targets.push_back(target);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_GT(
            command.value().linear.x,
            0.0);

        EXPECT_LE(
            command.value().linear.x,
            0.0100001);

        EXPECT_NEAR(
            command.value().angular.z,
            0.0,
            1.0e-8);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());
        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.stop(),
        bpe::BlockResult::SUCCESS);

    EXPECT_EQ(
        block.cleanup(),
        bpe::BlockResult::SUCCESS);
}

TEST(MpcControllerBlock, StopsWhenActiveMissionOdometryTimesOut)
{
    using CrawlerTarget = crawler_msgs::msg::CrawlerTarget;

    const YAML::Node config =
        loadConfiguration("odometry_timeout");

    bpe::TypedProducer<nav_msgs::msg::Odometry>
        odometry_writer;

    bpe::TypedProducer<crawler_msgs::msg::CrawlerMission>
        mission_writer;

    bpe::TypedConsumer<geometry_msgs::msg::Twist>
        command_reader;

    bpe::TypedConsumer<std_msgs::msg::Bool>
        cutting_reader;

    odometry_writer.bind(
        "test_mpc_odometry_odometry_timeout");

    mission_writer.bind(
        "test_mpc_mission_odometry_timeout");

    command_reader.bind(
        "test_mpc_command_odometry_timeout");

    cutting_reader.bind(
        "test_mpc_cutting_odometry_timeout");

    plugin::MpcControllerBlock block;

    ASSERT_EQ(
        block.configure(config),
        bpe::BlockResult::SUCCESS);

    ASSERT_EQ(
        block.start(),
        bpe::BlockResult::SUCCESS);

    {
        auto output =
            odometry_writer.write_access();

        auto& odometry = output.value();
        odometry = nav_msgs::msg::Odometry{};

        odometry.pose.pose.orientation.w = 1.0;
        odometry.twist.twist.linear.x = 0.0;
        odometry.twist.twist.angular.z = 0.0;
    }

    {
        auto output =
            mission_writer.write_access();

        auto& mission = output.value();
        mission = crawler_msgs::msg::CrawlerMission{};

        crawler_msgs::msg::CrawlerTarget target;
        target.pose.position.x = 0.5;
        target.pose.position.y = 0.0;
        target.pose.orientation.w = 1.0;
        target.mode = CrawlerTarget::REACH;

        mission.targets.push_back(target);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());
        EXPECT_GT(command.value().linear.x, 0.0);
    }

    std::this_thread::sleep_for(
        std::chrono::milliseconds(300));

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::FAILURE);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_DOUBLE_EQ(
            command.value().linear.x,
            0.0);

        EXPECT_DOUBLE_EQ(
            command.value().angular.z,
            0.0);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());
        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.stop(),
        bpe::BlockResult::SUCCESS);

    EXPECT_EQ(
        block.cleanup(),
        bpe::BlockResult::SUCCESS);
}

TEST(MpcControllerBlock, StopsWhenOdometryIsNonFinite)
{
    using CrawlerTarget = crawler_msgs::msg::CrawlerTarget;

    const YAML::Node config =
        loadConfiguration("non_finite");

    bpe::TypedProducer<nav_msgs::msg::Odometry>
        odometry_writer;

    bpe::TypedProducer<crawler_msgs::msg::CrawlerMission>
        mission_writer;

    bpe::TypedConsumer<geometry_msgs::msg::Twist>
        command_reader;

    bpe::TypedConsumer<std_msgs::msg::Bool>
        cutting_reader;

    odometry_writer.bind(
        "test_mpc_odometry_non_finite");

    mission_writer.bind(
        "test_mpc_mission_non_finite");

    command_reader.bind(
        "test_mpc_command_non_finite");

    cutting_reader.bind(
        "test_mpc_cutting_non_finite");

    plugin::MpcControllerBlock block;

    ASSERT_EQ(
        block.configure(config),
        bpe::BlockResult::SUCCESS);

    ASSERT_EQ(
        block.start(),
        bpe::BlockResult::SUCCESS);

    {
        auto output =
            odometry_writer.write_access();

        auto& odometry = output.value();
        odometry = nav_msgs::msg::Odometry{};

        odometry.pose.pose.orientation.w = 1.0;
        odometry.twist.twist.linear.x = 0.0;
        odometry.twist.twist.angular.z = 0.0;
    }

    {
        auto output =
            mission_writer.write_access();

        auto& mission = output.value();
        mission = crawler_msgs::msg::CrawlerMission{};

        crawler_msgs::msg::CrawlerTarget target;
        target.pose.position.x = 0.5;
        target.pose.position.y = 0.0;
        target.pose.orientation.w = 1.0;
        target.mode = CrawlerTarget::REACH;

        mission.targets.push_back(target);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());
        EXPECT_GT(command.value().linear.x, 0.0);
    }

    {
        auto output =
            odometry_writer.write_access();

        auto& odometry = output.value();
        odometry.pose.pose.position.x =
            std::numeric_limits<double>::quiet_NaN();
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::FAILURE);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_DOUBLE_EQ(
            command.value().linear.x,
            0.0);

        EXPECT_DOUBLE_EQ(
            command.value().angular.z,
            0.0);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());
        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.stop(),
        bpe::BlockResult::SUCCESS);

    EXPECT_EQ(
        block.cleanup(),
        bpe::BlockResult::SUCCESS);
}

TEST(MpcControllerBlock, RejectsNewMissionWhileActiveMissionIsRunning)
{
    using CrawlerTarget = crawler_msgs::msg::CrawlerTarget;

    const YAML::Node config =
        loadConfiguration("mission_replacement");

    bpe::TypedProducer<nav_msgs::msg::Odometry>
        odometry_writer;

    bpe::TypedProducer<crawler_msgs::msg::CrawlerMission>
        mission_writer;

    bpe::TypedConsumer<geometry_msgs::msg::Twist>
        command_reader;

    bpe::TypedConsumer<std_msgs::msg::Bool>
        cutting_reader;

    odometry_writer.bind(
        "test_mpc_odometry_mission_replacement");

    mission_writer.bind(
        "test_mpc_mission_mission_replacement");

    command_reader.bind(
        "test_mpc_command_mission_replacement");

    cutting_reader.bind(
        "test_mpc_cutting_mission_replacement");

    plugin::MpcControllerBlock block;

    ASSERT_EQ(
        block.configure(config),
        bpe::BlockResult::SUCCESS);

    ASSERT_EQ(
        block.start(),
        bpe::BlockResult::SUCCESS);

    {
        auto output =
            odometry_writer.write_access();

        auto& odometry = output.value();
        odometry = nav_msgs::msg::Odometry{};

        odometry.pose.pose.orientation.w = 1.0;
        odometry.twist.twist.linear.x = 0.0;
        odometry.twist.twist.angular.z = 0.0;
    }

    {
        auto output =
            mission_writer.write_access();

        auto& mission = output.value();
        mission = crawler_msgs::msg::CrawlerMission{};

        crawler_msgs::msg::CrawlerTarget target;
        target.pose.position.x = 0.5;
        target.pose.position.y = 0.0;
        target.pose.orientation.w = 1.0;
        target.mode = CrawlerTarget::REACH;

        mission.targets.push_back(target);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    double first_linear_velocity = 0.0;

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());
        EXPECT_GT(command.value().linear.x, 0.0);

        first_linear_velocity = command.value().linear.x;
    }

    {
        auto output =
            mission_writer.write_access();

        auto& mission = output.value();
        mission = crawler_msgs::msg::CrawlerMission{};

        crawler_msgs::msg::CrawlerTarget replacement_target;
        replacement_target.pose.position.x = -0.5;
        replacement_target.pose.position.y = 0.0;
        replacement_target.pose.orientation.w = 1.0;
        replacement_target.mode = CrawlerTarget::REACH;

        mission.targets.push_back(replacement_target);
    }

    EXPECT_EQ(
        block.execute(),
        bpe::ExecutionResult::SUCCESS);

    {
        auto command =
            command_reader.read_access();

        ASSERT_TRUE(command.has_new_value());

        EXPECT_GT(
            command.value().linear.x,
            first_linear_velocity);

        EXPECT_LE(
            command.value().linear.x - first_linear_velocity,
            0.0100001);

        EXPECT_NEAR(
            command.value().angular.z,
            0.0,
            1.0e-8);
    }

    {
        auto cutting =
            cutting_reader.read_access();

        ASSERT_TRUE(cutting.has_new_value());
        EXPECT_FALSE(cutting.value().data);
    }

    EXPECT_EQ(
        block.stop(),
        bpe::BlockResult::SUCCESS);

    EXPECT_EQ(
        block.cleanup(),
        bpe::BlockResult::SUCCESS);
}
