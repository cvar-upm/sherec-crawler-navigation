// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>

#include <chrono>
#include <optional>

#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/ischeduled_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>

#include <scn_msgs/msg/crawler_mission.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "scn_mpc_controller/core/mission_executor.hpp"
#include "controller_configuration.hpp"

namespace scn_mpc_controller_plugins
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

    void startPendingMission(const scn_mpc_controller::core::State& state,
        const scn_mpc_controller::core::Input& measured_input);

    bool publishControllerOutput(const scn_mpc_controller::core::Input& command,
        std::uint8_t tool_state) noexcept;

    bool publishSafeStop() noexcept;

    bpe::TypedConsumer<nav_msgs::msg::Odometry> odometry_input_;
    bpe::TypedConsumer<scn_msgs::msg::CrawlerMission> mission_input_;
    bpe::TypedProducer<geometry_msgs::msg::Twist> command_output_;
    bpe::TypedProducer<std_msgs::msg::UInt8> tool_state_output_;

    MpcControllerConfiguration configuration_{};
    scn_mpc_controller::core::MissionExecutionState execution_state_{};

    std::optional<nav_msgs::msg::Odometry> latest_odometry_;
    std::optional<scn_msgs::msg::CrawlerMission> pending_mission_;

    Clock::time_point last_odometry_arrival_{};

    bool configured_{false};
    bool running_{false};
};

} // namespace scn_mpc_controller_plugins
