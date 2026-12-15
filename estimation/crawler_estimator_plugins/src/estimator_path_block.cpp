// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <stdexcept>

#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/itimer_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

namespace crawler_estimator_plugins
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double stampToSeconds(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<double>(stamp.sec) + 1.0e-9 * static_cast<double>(stamp.nanosec);

}

double quaternionAngularDistance(const geometry_msgs::msg::Quaternion& lhs, const geometry_msgs::msg::Quaternion& rhs)
{
    const double lhs_norm = std::sqrt(lhs.x * lhs.x + lhs.y * lhs.y + lhs.z * lhs.z + lhs.w * lhs.w);
    const double rhs_norm = std::sqrt(rhs.x * rhs.x + rhs.y * rhs.y + rhs.z * rhs.z + rhs.w * rhs.w);

    if (lhs_norm <= 0.0 || rhs_norm <= 0.0) {
        return 0.0;
    }

    double dot = lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z + lhs.w * rhs.w;
    dot /= (lhs_norm * rhs_norm);
    dot = std::abs(dot);
    dot = std::clamp(dot, 0.0, 1.0);

    return 2.0 * std::acos(dot);
}

} // namespace

class EstimatorPathBlock final : public bpe::IBlockPlugin, public bpe::ITimerBlock
{
public:
    bpe::BlockResult configure(const bpe::BlockConfig& config) override
    {
        try {
            if (!config["odometry_input"] || !config["path_output"]) {
                return bpe::BlockResult::FAILURE;
            }
            odometry_input_.bind(config["odometry_input"].as<std::string>());
            path_output_.bind(config["path_output"].as<std::string>());
            if (config["enabled"]){
                enabled_ = config["enabled"].as<bool>();
            }
            if (config["sample_period"]) {
                sample_period_ = config["sample_period"].as<double>();
            }
            if (config["max_points"]) {
                max_points_ = config["max_points"].as<std::size_t>();
            }
            if (config["minimum_distance"]) {
                minimum_distance_ = config["minimum_distance"].as<double>();
            }
            if (config["minimum_angle_deg"]) {
                minimum_angle_ = config["minimum_angle_deg"].as<double>() * kPi / 180.0;
            }
            if (sample_period_ < 0.0) {
                throw std::runtime_error("sample_period must be non-negative");
            }
            if (max_points_ == 0) {
                throw std::runtime_error("max_points must be greater than zero");
            }
            if (minimum_distance_ < 0.0 || minimum_angle_ < 0.0) {
                throw std::runtime_error("Path thresholds cannot be negative");
            }
            return bpe::BlockResult::SUCCESS;
        } catch (const std::exception& error) {
            std::cerr << "EstimatorPathBlock::configure() failed: " << error.what() << std::endl;
            return bpe::BlockResult::FAILURE;
        }
    }

    bpe::BlockResult start() override
    {
        path_ = nav_msgs::msg::Path();
        path_.poses.reserve(max_points_);
        have_last_pose_ = false;
        last_recorded_stamp_ = 0.0;
        return bpe::BlockResult::SUCCESS;
    }

    bpe::BlockResult cleanup() override
    {
        path_ = nav_msgs::msg::Path();
        have_last_pose_ = false;
        last_recorded_stamp_ = 0.0;
        return bpe::BlockResult::SUCCESS;
    }

    bpe::BlockResult stop() override
    {
        return bpe::BlockResult::SUCCESS;
    }

    bpe::ExecutionResult execute() override
    {
        if (!enabled_) {
            return bpe::ExecutionResult::SUCCESS;
        }
        auto input = odometry_input_.read_access();
        if (!input.has_new_value()) {
            return bpe::ExecutionResult::SUCCESS;
        }
        const nav_msgs::msg::Odometry& odometry = input.value();
        const double stamp = stampToSeconds(odometry.header.stamp);
        if (have_last_pose_ && stamp + 1.0e-12 < last_recorded_stamp_) {
            path_ = nav_msgs::msg::Path{};
            path_.poses.reserve(max_points_);
            have_last_pose_ = false;
        }
        if (have_last_pose_ && stamp - last_recorded_stamp_ < sample_period_) {
            return bpe::ExecutionResult::SUCCESS;
        }
        if (have_last_pose_ && !shouldRecord(odometry)) {
            return bpe::ExecutionResult::SUCCESS;
        }
        appendPose(odometry);
        auto output = path_output_.write_access();
        output.value() = path_;
        return bpe::ExecutionResult::SUCCESS;
    }

private:
    bool shouldRecord(const nav_msgs::msg::Odometry& odometry) const
    {
        const auto& previous = path_.poses.back().pose.position;
        const auto& current = odometry.pose.pose.position;
        const double dx = current.x - previous.x;
        const double dy = current.y - previous.y;
        const double dz = current.z - previous.z;
        const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double angle = quaternionAngularDistance(path_.poses.back().pose.orientation, odometry.pose.pose.orientation);
        return distance >= minimum_distance_ || angle >= minimum_angle_;
    }

    void appendPose(const nav_msgs::msg::Odometry& odometry)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = odometry.header;
        pose.pose = odometry.pose.pose;

        path_.header = odometry.header;
        path_.poses.push_back(pose);
        if (path_.poses.size() > max_points_) {
            const std::size_t excess = path_.poses.size() - max_points_;
            path_.poses.erase(path_.poses.begin(), path_.poses.begin() + static_cast<std::ptrdiff_t>(excess));
        }

        last_recorded_stamp_ = stampToSeconds(odometry.header.stamp);
        have_last_pose_ = true;
    }

    bpe::TypedConsumer<nav_msgs::msg::Odometry> odometry_input_;
    bpe::TypedProducer<nav_msgs::msg::Path> path_output_;
    nav_msgs::msg::Path path_;

    bool enabled_{true};
    bool have_last_pose_{false};

    double sample_period_{0.1};
    double minimum_distance_{0.01};
    double minimum_angle_{1.0 * kPi / 180.0};
    double last_recorded_stamp_{0.0};

    std::size_t max_points_{1000};
};

} // namespace crawler_estimator_plugins

PLUGINLIB_EXPORT_CLASS(crawler_estimator_plugins::EstimatorPathBlock, bpe::IBlockPlugin)
