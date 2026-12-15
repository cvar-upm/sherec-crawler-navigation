// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include <crawler_msgs/msg/crawler_target.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>

#include "crawler_mpc_controller_plugins/mission_adapter.hpp"
#include "crawler_mpc_controller/core/mission.hpp"

namespace crawler_mpc_controller_plugins
{

namespace
{

namespace core = crawler_mpc_controller::core;

bool isFinite(double value)
{
    return std::isfinite(value);
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& quaternion)
{
    if (!isFinite(quaternion.x) || !isFinite(quaternion.y) || !isFinite(quaternion.z) || !isFinite(quaternion.w))
    {
        throw std::invalid_argument("Quaternion contains a non-finite value");
    }

    const double norm_squared = quaternion.x * quaternion.x + quaternion.y * quaternion.y
        + quaternion.z * quaternion.z + quaternion.w * quaternion.w;
    if (!isFinite(norm_squared) || norm_squared <= std::numeric_limits<double>::epsilon())
    {
        throw std::invalid_argument("Quaternion contains a non-finite value");
    }

    // Normalize
    const double inverse_norm = 1.0 / std::sqrt(norm_squared);
    const double x = quaternion.x * inverse_norm;
    const double y = quaternion.y * inverse_norm;
    const double z = quaternion.z * inverse_norm;
    const double w = quaternion.w * inverse_norm;

    const double sin_yaw = 2.0 * (w * z + x * y);
    const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);

    return std::atan2(sin_yaw, cos_yaw);
}

core::State stateFromPose(const geometry_msgs::msg::Pose& pose)
{
    if (!isFinite(pose.position.x) || !isFinite(pose.position.y))
    {
        throw std::invalid_argument("Pose position contains a non-finite value");
    }

    core::State state;
    state.x = pose.position.x;
    state.y = pose.position.y;
    state.yaw = yawFromQuaternion(pose.orientation);
    return state;
}

} // namespace

core::State stateFromOdometry(const nav_msgs::msg::Odometry& odometry)
{
    return stateFromPose(odometry.pose.pose);
}

core::Input inputFromOdometry(const nav_msgs::msg::Odometry& odometry)
{
    const double linear_velocity = odometry.twist.twist.linear.x;
    const double angular_velocity = odometry.twist.twist.angular.z;

    if (!isFinite(linear_velocity) || !isFinite(angular_velocity))
    {
        throw std::invalid_argument("Odometry velocity contains a non-finite value");
    }

    core::Input input;
    input.linear_velocity = linear_velocity;
    input.angular_velocity = angular_velocity;
    return input;
}

std::vector<crawler_mpc_controller::core::MissionTarget> missionFromMessage(const crawler_msgs::msg::CrawlerMission& mission)
{
    using CrawlerTarget = crawler_msgs::msg::CrawlerTarget;

    if (mission.targets.empty())
    {
        throw std::invalid_argument("Mission must contain at least one target");
    }

    constexpr std::uint16_t known_modes = CrawlerTarget::REACH | CrawlerTarget::PASS | CrawlerTarget::CUTTING | CrawlerTarget::BACKWARD;

    std::vector<core::MissionTarget> targets;
    targets.reserve(mission.targets.size());

    for (const auto& source : mission.targets)
    {
        const auto unknown_modes = static_cast<std::uint16_t>(source.mode & static_cast<std::uint16_t>(~known_modes));

        if (unknown_modes != 0)
        {
            throw std::invalid_argument("Mission target contains an unknown mode bit");
        }

        core::MissionTarget target;
        target.pose = stateFromPose(source.pose);

        target.arrival_behavior = (source.mode & CrawlerTarget::PASS) != 0U ? core::ArrivalBehavior::Pass : core::ArrivalBehavior::Stop;
        target.direction_after_target = (source.mode & CrawlerTarget::BACKWARD) != 0U ? core::TravelDirection::Backward : core::TravelDirection::Forward;
        target.cutting_after_target = (source.mode & CrawlerTarget::CUTTING) != 0U;

        targets.push_back(target);
    }

    return targets;
}

}  // namespace crawler_mpc_controller_plugins
