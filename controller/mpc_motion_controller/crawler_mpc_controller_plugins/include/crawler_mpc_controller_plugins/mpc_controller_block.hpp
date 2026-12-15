// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <chrono>
#include <optional>

#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/ischeduled_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>

#include <crawler_msgs/msg/crawler_mission.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>

#include "crawler_mpc_controller/core/mission_executor.hpp"
#include "crawler_mpc_controller_plugins/controller_configuration.hpp"

namespace crawler_mpc_controller_plugins
{

class MpcControllerBlock final : public bpe::IBlockPlugin, public bpe::IScheduledBlock
{
public:
    bpe::BlockResult configure(const bpe::BlockConfig& config) override;
    bpe::BlockResult start() override;
    bpe::BlockResult stop() override;
    bpe::BlockResult cleanup() override;
    bpe::ExecutionResult execute() override;

private:
    using Clock = std::chrono::steady_clock;

    void resetRuntimeState();
    void collectOdometry(const Clock::time_point& now);
    void collectMission();
    bool odometryIsFresh(const Clock::time_point& now);

    void startPendingMission(const crawler_mpc_controller::core::State& state,
        const crawler_mpc_controller::core::Input& measured_input);

    bool publishControllerOutput(const crawler_mpc_controller::core::Input& command,
        bool cutting) noexcept;

    bool publishSafeStop() noexcept;

    bpe::TypedConsumer<nav_msgs::msg::Odometry> odometry_input_;
    bpe::TypedConsumer<crawler_msgs::msg::CrawlerMission> mission_input_;
    bpe::TypedProducer<geometry_msgs::msg::Twist> command_output_;
    bpe::TypedProducer<std_msgs::msg::Bool> cutting_output_;

    MpcControllerConfiguration configuration_{};
    crawler_mpc_controller::core::MissionExecutionState execution_state_{};

    std::optional<nav_msgs::msg::Odometry> latest_odometry_;
    std::optional<crawler_msgs::msg::CrawlerMission> pending_mission_;

    Clock::time_point last_odometry_arrival_{};

    bool configured_{false};
    bool running_{false};
};

} // namespace crawler_mpc_controller_plugins
