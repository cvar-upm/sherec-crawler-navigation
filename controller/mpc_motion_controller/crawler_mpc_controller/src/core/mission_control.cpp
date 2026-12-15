// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "crawler_mpc_controller/core/mission_control.hpp"
#include "crawler_mpc_controller/core/mission_supervisor.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

void validateMissionControlParameters(const MissionControlParameters& parameters)
{
    if (!std::isfinite(parameters.dt) || parameters.dt <= 0.0) {
        throw std::invalid_argument("Mission-control time step must be positive and finite.");
    }

    if (parameters.horizon_steps == 0U) {
        throw std::invalid_argument("Mission-control horizon must contain at least one step.");
    }

    const AccelerationLimits& acceleration = parameters.acceleration_limits;

    if (!std::isfinite(acceleration.maximum_linear_acceleration) || acceleration.maximum_linear_acceleration <= 0.0) {
        throw std::invalid_argument("Maximum linear acceleration must be positive and finite.");
    }

    if (!std::isfinite(acceleration.maximum_angular_acceleration) || acceleration.maximum_angular_acceleration <= 0.0) {
        throw std::invalid_argument("Maximum angular acceleration must be positive and finite.");
    }
}

double moveToward(const double value, const double target, const double maximum_step)
{
    return value + std::clamp(target - value, -maximum_step, maximum_step);
}

Input decelerateToStop(const Input& previous_command, const AccelerationLimits& limits, const double dt)
{
    Input command;
    command.linear_velocity = moveToward(previous_command.linear_velocity, 0.0, limits.maximum_linear_acceleration * dt);
    command.angular_velocity = moveToward(previous_command.angular_velocity, 0.0, limits.maximum_angular_acceleration * dt);
    return command;
}

MissionControlResult finishStep(MissionExecutionState& execution, MissionControlResult result)
{
    execution.previous_command = result.command;
    return result;
}

} // namespace

MissionControlResult stepMissionControl(MissionExecutionState& execution, const State& current_state,
    const double measured_linear_velocity, const double measured_angular_velocity, const MissionControlParameters& parameters)
{
    validateMissionControlParameters(parameters);

    updateMissionExecution(execution, current_state, measured_linear_velocity, measured_angular_velocity, parameters.execution);

    MissionControlResult result;
    result.cutting_requested = isCuttingRequested(execution);

    // Idle, Completed and Emergency all produce a safe zero command.
    if (execution.status != MissionExecutionStatus::Running) {
        return finishStep(execution, result);
    }

    if (execution.motion_mode == MissionMotionMode::WaitingForStop) {
        result.command = decelerateToStop(execution.previous_command, parameters.acceleration_limits, parameters.dt);
        return finishStep(execution, result);
    }

    std::vector<Reference> references;

    const LqrWeights* selected_weights = nullptr;
    const ControlLimits* selected_limits = nullptr;

    if (execution.motion_mode == MissionMotionMode::Rotating) {
        const MissionSegment& active_segment = execution.segments[execution.active_segment_index];
        const double desired_yaw = desiredTravelYaw(active_segment);

        references = generateRotationReferenceHorizon(current_state, desired_yaw,
            parameters.rotation_reference, parameters.dt, parameters.horizon_steps);
        selected_weights = &parameters.rotation_weights;
        selected_limits = &parameters.rotation_limits;
    } else if (execution.motion_mode == MissionMotionMode::Tracking) {
        references = generateMissionReferenceHorizon(execution.segments, execution.active_segment_index,
            execution.progress, parameters.tracking_reference, parameters.dt, parameters.horizon_steps);
        selected_weights = &parameters.tracking_weights;
        selected_limits = &parameters.tracking_limits;
    } else {
        throw std::logic_error("Unsupported mission motion mode.");
    }

    result.qp_attempted = true;

    const BoxMpcControlResult control = computeBoxConstrainedMpcControl(current_state, references, parameters.dt,
        *selected_weights, *selected_limits, parameters.acceleration_limits, execution.previous_command,
        execution.previous_mpc_decision, parameters.qp_options);

    result.qp_converged = control.qp_solution.converged;
    result.qp_iterations = control.qp_solution.iterations;

    // Never use an unconverged QP result to command the robot.
    if (!control.qp_solution.converged) {
        requestMissionEmergency(execution);

        result.command = Input{};
        result.cutting_requested = false;

        return finishStep(execution, result);
    }

    result.command = control.command;

    // Save the current solution so that the next control cycle can use it as a warm start.
    execution.previous_mpc_decision = control.qp_solution.decision;

    return finishStep(execution, result);
}

} // namespace crawler_mpc_controller::core
