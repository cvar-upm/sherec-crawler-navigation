// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <iostream>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/itimer_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

namespace crawler_estimator_plugins
{

// Estimated odometry -> TF message (odometry frame -> child frame) on the blackboard; a RosOutputBlock publishes it
// on /tf. The frames are those of the odometry (StateEstimatorBlock world_frame / base_frame) unless overridden.
class EstimatorTfBlock final : public bpe::IBlockPlugin, public bpe::ITimerBlock
{
public:
    bpe::BlockResult configure(const bpe::BlockConfig& config) override
    {
        try {
            if (!config["odometry_input"] || !config["tf_output"]) {
                std::cerr << "EstimatorTfBlock: needs odometry_input and tf_output" << std::endl;
                return bpe::BlockResult::FAILURE;
            }
            odometry_input_.bind(config["odometry_input"].as<std::string>());
            tf_output_.bind(config["tf_output"].as<std::string>());
            if (config["parent_frame"]) {
                parent_frame_ = config["parent_frame"].as<std::string>();
            }
            if (config["child_frame"]) {
                child_frame_ = config["child_frame"].as<std::string>();
            }
            return bpe::BlockResult::SUCCESS;
        } catch (const std::exception& error) {
            std::cerr << "EstimatorTfBlock::configure() failed: " << error.what() << std::endl;
            return bpe::BlockResult::FAILURE;
        }
    }

    bpe::ExecutionResult execute() override
    {
        auto input = odometry_input_.read_access();
        if (!input.has_new_value()) {
            return bpe::ExecutionResult::SUCCESS;
        }
        const nav_msgs::msg::Odometry& odometry = input.value();

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = odometry.header.stamp;
        transform.header.frame_id = parent_frame_.empty() ? odometry.header.frame_id : parent_frame_;
        transform.child_frame_id = child_frame_.empty() ? odometry.child_frame_id : child_frame_;
        transform.transform.translation.x = odometry.pose.pose.position.x;
        transform.transform.translation.y = odometry.pose.pose.position.y;
        transform.transform.translation.z = odometry.pose.pose.position.z;
        transform.transform.rotation = odometry.pose.pose.orientation;

        auto output = tf_output_.write_access();
        output.value().transforms.assign(1, transform);
        return bpe::ExecutionResult::SUCCESS;
    }

private:
    bpe::TypedConsumer<nav_msgs::msg::Odometry> odometry_input_;
    bpe::TypedProducer<tf2_msgs::msg::TFMessage> tf_output_;
    std::string parent_frame_;
    std::string child_frame_;
};

} // namespace crawler_estimator_plugins

PLUGINLIB_EXPORT_CLASS(crawler_estimator_plugins::EstimatorTfBlock, bpe::IBlockPlugin)
