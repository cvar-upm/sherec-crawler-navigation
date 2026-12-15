// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include <scn_msgs/msg/crawler_mission.hpp>
#include <scn_msgs/msg/crawler_target.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "mission_adapter.hpp"

namespace adapter = scn_mpc_controller_plugins;
namespace core = scn_mpc_controller::core;

namespace
{

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
    geometry_msgs::msg::Quaternion quaternion;
    quaternion.z = std::sin(0.5 * yaw);
    quaternion.w = std::cos(0.5 * yaw);
    return quaternion;
}

}  // namespace

TEST(MissionAdapter, ConvertsOdometryState)
{
    constexpr double yaw = 0.6;

    nav_msgs::msg::Odometry odometry;
    odometry.pose.pose.position.x = 1.2;
    odometry.pose.pose.position.y = -0.4;
    odometry.pose.pose.orientation =
        quaternionFromYaw(yaw);

    const core::State state =
        adapter::stateFromOdometry(odometry);

    EXPECT_DOUBLE_EQ(state.x, 1.2);
    EXPECT_DOUBLE_EQ(state.y, -0.4);
    EXPECT_NEAR(state.yaw, yaw, 1.0e-12);
}

TEST(MissionAdapter, ConvertsOdometryInput)
{
    nav_msgs::msg::Odometry odometry;
    odometry.twist.twist.linear.x = 0.07;
    odometry.twist.twist.angular.z = -0.03;

    const core::Input input =
        adapter::inputFromOdometry(odometry);

    EXPECT_DOUBLE_EQ(input.linear_velocity, 0.07);
    EXPECT_DOUBLE_EQ(input.angular_velocity, -0.03);
}

TEST(MissionAdapter, ConvertsMissionTargets)
{
    using CrawlerTarget =
        scn_msgs::msg::CrawlerTarget;

    scn_msgs::msg::CrawlerMission mission;
    mission.targets.resize(2);

    mission.targets[0].pose.position.x = 1.0;
    mission.targets[0].pose.orientation.w = 1.0;
    mission.targets[0].maneuver = CrawlerTarget::PASS;
    mission.targets[0].backward = false;
    mission.targets[0].tool_state = CrawlerTarget::CLEANING;

    mission.targets[1].pose.position.x = 2.0;
    mission.targets[1].pose.orientation.w = 1.0;
    mission.targets[1].maneuver = 0;
    mission.targets[1].backward = true;
    mission.targets[1].tool_state = CrawlerTarget::CUTTING | CrawlerTarget::CLEANING;

    const auto targets =
        adapter::missionFromMessage(mission);

    ASSERT_EQ(targets.size(), 2U);

    EXPECT_EQ(
        targets[0].arrival_behavior,
        core::ArrivalBehavior::Pass);

    EXPECT_EQ(
        targets[0].direction_after_target,
        core::TravelDirection::Forward);

    EXPECT_EQ(targets[0].tool_state_after_target, CrawlerTarget::CLEANING);

    EXPECT_EQ(
        targets[1].arrival_behavior,
        core::ArrivalBehavior::Stop);

    EXPECT_EQ(
        targets[1].direction_after_target,
        core::TravelDirection::Backward);

    EXPECT_EQ(targets[1].tool_state_after_target, CrawlerTarget::CUTTING | CrawlerTarget::CLEANING);
}

TEST(MissionAdapter, PreservesToolStateBits)
{
    scn_msgs::msg::CrawlerMission mission;
    mission.targets.resize(1);
    mission.targets[0].pose.orientation.w = 1.0;
    mission.targets[0].tool_state = 0xa5;

    const auto targets = adapter::missionFromMessage(mission);
    ASSERT_EQ(targets.size(), 1U);
    EXPECT_EQ(targets[0].tool_state_after_target, 0xa5U);
}

TEST(MissionAdapter, RejectsUnknownManeuver)
{
    scn_msgs::msg::CrawlerMission mission;
    mission.targets.resize(1);
    mission.targets[0].pose.orientation.w = 1.0;
    mission.targets[0].maneuver = 0x80;

    EXPECT_THROW(adapter::missionFromMessage(mission), std::invalid_argument);
}

TEST(MissionAdapter, RejectsEmptyMission)
{
    const scn_msgs::msg::CrawlerMission mission;

    EXPECT_THROW(
        adapter::missionFromMessage(mission),
        std::invalid_argument);
}

TEST(MissionAdapter, RejectsNonFiniteOdometry)
{
    nav_msgs::msg::Odometry odometry;
    odometry.pose.pose.position.x =
        std::numeric_limits<double>::quiet_NaN();

    odometry.pose.pose.orientation.w = 1.0;

    EXPECT_THROW(
        adapter::stateFromOdometry(odometry),
        std::invalid_argument);
}

TEST(MissionAdapter, RejectsInvalidQuaternion)
{
    nav_msgs::msg::Odometry odometry;
    odometry.pose.pose.orientation.w = 0.0;

    EXPECT_THROW(
        adapter::stateFromOdometry(odometry),
        std::invalid_argument);
}
