// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller_plugins/mpc_controller_block.hpp"

#include <cmath>
#include <iostream>
#include <utility>

#include <pluginlib/class_list_macros.hpp>

#include "crawler_mpc_controller/core/mission.hpp"
#include "crawler_mpc_controller_plugins/mission_adapter.hpp"

namespace crawler_mpc_controller_plugins
{

namespace core = crawler_mpc_controller::core;

namespace
{

bool mayStartMission(const core::MissionExecutionState& execution)
{
    return execution.status == core::MissionExecutionStatus::Idle || execution.status == core::MissionExecutionStatus::Completed;
}

}  // namespace

bpe::BlockResult MpcControllerBlock::configure(const bpe::BlockConfig& config)
{
    if (configured_)
    {
        std::cerr << "MpcControllerBlock is already configured" << std::endl;
        return bpe::BlockResult::FAILURE;
    }

    try
    {
        configuration_ = parseMpcControllerConfiguration(config);
        odometry_input_.bind(configuration_.odometry_input);
        mission_input_.bind(configuration_.mission_input);
        command_output_.bind(configuration_.command_output);
        cutting_output_.bind(configuration_.cutting_output);

        configured_ = true;
        return bpe::BlockResult::SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << "MpcControllerBlock::configure() failed: " << error.what() << std::endl;
        return bpe::BlockResult::FAILURE;
    }
}

bpe::BlockResult MpcControllerBlock::start()
{
    if (!configured_ || running_)
    {
        return bpe::BlockResult::FAILURE;
    }

    core::resetMissionExecution(execution_state_);
    resetRuntimeState();
    running_ = true;

    if (!publishSafeStop())
    {
        running_ = false;
        return bpe::BlockResult::FAILURE;
    }

    return bpe::BlockResult::SUCCESS;
}

bpe::ExecutionResult MpcControllerBlock::execute()
{
    if (!running_)
    {
        return bpe::ExecutionResult::FAILURE;
    }

    const Clock::time_point now = Clock::now();

    try
    {
        collectOdometry(now);
        collectMission();

        // Don't compute control output when no state or state is stale.
        if (!odometryIsFresh(now))
        {
            const bool mission_was_running = execution_state_.status == core::MissionExecutionStatus::Running;
            if (mission_was_running)
            {
                core::requestMissionEmergency(execution_state_);
            }

            const bool published = publishSafeStop();
            return published && !mission_was_running ? bpe::ExecutionResult::SUCCESS : bpe::ExecutionResult::FAILURE;
        }

        // Check for NaN, Inf, and invalid quaternion
        const core::State current_state = stateFromOdometry(*latest_odometry_);
        const core::Input measured_input = inputFromOdometry(*latest_odometry_);

        if (pending_mission_ && mayStartMission(execution_state_))
        {
            startPendingMission(current_state, measured_input);
        }

        // Zero command for Idle, Completed, and Emergency
        if (execution_state_.status != core::MissionExecutionStatus::Running)
        {
            const bool published = publishSafeStop();
            const bool healthy = execution_state_.status != core::MissionExecutionStatus::Emergency;
            return published && healthy ? bpe::ExecutionResult::SUCCESS : bpe::ExecutionResult::FAILURE;
        }

        const core::MissionControlResult result = core::stepMissionControl(execution_state_, current_state,
            measured_input.linear_velocity, measured_input.angular_velocity, configuration_.control);

        const bool published = publishControllerOutput(result.command, result.cutting_requested);
        const bool solver_ok = !result.qp_attempted || result.qp_converged;
        return published && solver_ok ? bpe::ExecutionResult::SUCCESS : bpe::ExecutionResult::FAILURE;
    }
    catch (const std::exception& error)
    {
        std::cerr << "MpcControllerBlock::execute() failed: " << error.what() << std::endl;

        pending_mission_.reset();
        core::requestMissionEmergency(execution_state_);
        publishSafeStop();

        return bpe::ExecutionResult::FAILURE;
    }
}

bpe::BlockResult MpcControllerBlock::stop()
{
    if (!configured_)
    {
        return bpe::BlockResult::FAILURE;
    }

    running_ = false;
    core::resetMissionExecution(execution_state_);
    resetRuntimeState();

    return publishSafeStop() ? bpe::BlockResult::SUCCESS : bpe::BlockResult::FAILURE;
}

bpe::BlockResult MpcControllerBlock::cleanup()
{
    running_ = false;
    core::resetMissionExecution(execution_state_);
    resetRuntimeState();
    configured_ = false;

    return bpe::BlockResult::SUCCESS;
}

void MpcControllerBlock::resetRuntimeState()
{
    latest_odometry_.reset();
    pending_mission_.reset();
    last_odometry_arrival_ = Clock::time_point{};
}

void MpcControllerBlock::collectOdometry(const Clock::time_point& now)
{
    auto input = odometry_input_.read_access();
    if (!input.has_new_value())
    {
        return;
    }

    latest_odometry_ = input.value();
    last_odometry_arrival_ = now;
}

void MpcControllerBlock::collectMission()
{
    auto input = mission_input_.read_access();
    if (!input.has_new_value())
    {
        return;
    }

    if (!mayStartMission(execution_state_))
    {
        std::cerr << "MpcControllerBlock ignored a new mission because another mission is active or the controller is in Emergency" << std::endl;
        return;
    }

    if (pending_mission_)
    {
        std::cerr << "MpcControllerBlock ignored a new mission because a mission is already pending" << std::endl;
        return;
    }

    pending_mission_ = input.value();
}

bool MpcControllerBlock::odometryIsFresh(const Clock::time_point& now)
{
    if (!latest_odometry_)
    {
        return false;
    }

    const double age = std::chrono::duration<double>(now - last_odometry_arrival_).count();
    return age <= configuration_.max_odometry_age;
}

void MpcControllerBlock::startPendingMission(const core::State& state, const core::Input& measured_input)
{
    if (!pending_mission_)
    {
        return;
    }

    const std::vector<core::MissionTarget> targets = missionFromMessage(*pending_mission_);
    std::vector<core::MissionSegment> segments = core::buildMissionSegments(state, targets);

    execution_state_ = core::startMissionExecution(std::move(segments), state, measured_input.linear_velocity,
        configuration_.control.execution.supervisor);

    pending_mission_.reset();
}

bool MpcControllerBlock::publishControllerOutput(const core::Input& command, bool cutting) noexcept
{
    // Non-finite control output cannot be sent to the robot.
    const bool command_is_finite = std::isfinite(command.linear_velocity) && std::isfinite(command.angular_velocity);

    bool success = command_is_finite;

    try
    {
        auto output = command_output_.write_access();

        geometry_msgs::msg::Twist message;
        message.linear.x = command_is_finite ? command.linear_velocity : 0.0;
        message.angular.z = command_is_finite ? command.angular_velocity : 0.0;
        output.value() = message;
    }
    catch (...)
    {
        std::cerr << "Failed to publish velocity command" << std::endl;
        success = false;
    }

    try
    {
        auto output = cutting_output_.write_access();
        output.value().data = command_is_finite && cutting;
    }
    catch (...)
    {
        std::cerr << "Failed to publish cutting command" << std::endl;
        success = false;
    }

    return success;
}

bool MpcControllerBlock::publishSafeStop() noexcept
{
    return publishControllerOutput(core::Input{}, false);
}

}  // namespace crawler_mpc_controller_plugins

PLUGINLIB_EXPORT_CLASS(
    crawler_mpc_controller_plugins::MpcControllerBlock,
    bpe::IBlockPlugin)
