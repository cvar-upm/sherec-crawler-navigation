// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>
#include <utility>

#include "crawler_mpc_controller/core/mission_executor.hpp"
#include "crawler_mpc_controller/core/reference.hpp"
#include "crawler_mpc_controller/core/model.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

MissionMotionMode motionModeFromEntryAction(const SegmentEntryAction action)
{
    switch (action) {
        case SegmentEntryAction::Track:
            return MissionMotionMode::Tracking;
        case SegmentEntryAction::WaitForStop:
            return MissionMotionMode::WaitingForStop;
        case SegmentEntryAction::Rotate:
            return MissionMotionMode::Rotating;
    }
    throw std::invalid_argument("Invalid segment entry action");
}

void validateCurrentState(const State& current_state)
{
    if (!std::isfinite(current_state.x) || !std::isfinite(current_state.y) || !std::isfinite(current_state.yaw))
    {
        throw std::invalid_argument("Current state is not finite");
    }
}

void validateExecutionParameters(const MissionExecutionParameters& parameters)
{
    if (!std::isfinite(parameters.rotation_completion_tolerance) || parameters.rotation_completion_tolerance < 0.0)
    {
        throw std::invalid_argument("Rotation completion tolerance is not finite or negative");
    }

    if (parameters.rotation_completion_tolerance > parameters.supervisor.rotate_threshold) {
        throw std::invalid_argument("Rotation completion tolerance must not exceed rotate threshold.");
    }

    if (!std::isfinite(parameters.stopped_angular_velocity_tolerance) || parameters.stopped_angular_velocity_tolerance < 0.0)
    {
        throw std::invalid_argument("Stopped angular velocity tolerance must be finite and non-negative.");
    }

    if (!std::isfinite(parameters.arrival_tolerance) || parameters.arrival_tolerance < 0.0)
    {
        throw std::invalid_argument("Arrival tolerance must be finite and non-negative.");
    }
}

void validateMeasuredMotion(const double measured_linear_velocity, const double measured_angular_velocity)
{
    if (!std::isfinite(measured_linear_velocity)) {
        throw std::invalid_argument("Measured linear velocity must be finite.");
    }

    if (!std::isfinite(measured_angular_velocity)) {
        throw std::invalid_argument("Measured angular velocity must be finite.");
    }
}

void setMotionMode(MissionExecutionState& execution, const MissionMotionMode new_mode)
{
    if (execution.motion_mode == new_mode) {
        return;
    }

    execution.motion_mode = new_mode;
    execution.previous_mpc_decision.resize(0);
}

bool isRobotStopped(const double measured_linear_velocity, const double measured_angular_velocity, const MissionExecutionParameters& parameters)
{
    return
        std::abs(measured_linear_velocity) <= parameters.supervisor.stopped_linear_velocity_tolerance &&
        std::abs(measured_angular_velocity) <= parameters.stopped_angular_velocity_tolerance;
}

void enterActiveSegment(MissionExecutionState& execution, const State& current_state, const double measured_linear_velocity,
    const MissionExecutionParameters& parameters)
{
    if (execution.active_segment_index >= execution.segments.size()) {
        throw std::logic_error("Active segment index is out of bounds");
    }

    const MissionSegment& segment = execution.segments[execution.active_segment_index];
    const StraightPath path = makeStraightPath(segment.start, segment.goal);
    execution.progress = projectProgress(path, current_state);
    const SegmentEntryDecision decision = decideSegmentEntry(segment, current_state, measured_linear_velocity, parameters.supervisor);

    setMotionMode(execution, motionModeFromEntryAction(decision.action));

    execution.previous_mpc_decision.resize(0);
}

} // namespace

MissionExecutionState startMissionExecution(std::vector<MissionSegment> segments, const State& current_state,
    const double measured_linear_velocity, const MissionSupervisorParameters& supervisor_parameters)
{
    if (segments.empty())
    {
        throw std::invalid_argument("Segments are empty");
    }

    validateCurrentState(current_state);
    const MissionSegment& first_segment = segments.front();
    const StraightPath first_path = makeStraightPath(first_segment.start, first_segment.goal);
    const SegmentEntryDecision entry_decision = decideSegmentEntry(first_segment, current_state, measured_linear_velocity, supervisor_parameters);

    MissionExecutionState execution;

    execution.status = MissionExecutionStatus::Running;
    execution.motion_mode = motionModeFromEntryAction(entry_decision.action);
    execution.segments = stopAtInfeasiblePassTargets(std::move(segments), supervisor_parameters);
    execution.active_segment_index = 0U;
    execution.progress = projectProgress(first_path, current_state);
    execution.previous_mpc_decision.resize(0);

    return execution;
}

void updateMissionExecution(MissionExecutionState &execution, const State &current_state,
    const double measured_linear_velocity, const double measured_angular_velocity, const MissionExecutionParameters &parameters)
{
    if (execution.status != MissionExecutionStatus::Running)
    {
        return;
    }

    validateCurrentState(current_state);
    validateMeasuredMotion(measured_linear_velocity, measured_angular_velocity);
    validateExecutionParameters(parameters);

    if (execution.segments.empty()) {
        throw std::logic_error("Running mission contains no segments");
    }

    if (execution.active_segment_index >= execution.segments.size()) {
        throw std::logic_error("Active segment index is out of bounds");
    }

    const MissionSegment& active_segment = execution.segments[execution.active_segment_index];

    // motion_mode: WaitingForStop, Rotating, Tracking
    if (execution.motion_mode == MissionMotionMode::WaitingForStop) {
        const SegmentEntryDecision decision = decideSegmentEntry(active_segment, current_state, measured_linear_velocity, parameters.supervisor);
        setMotionMode(execution, motionModeFromEntryAction(decision.action));

        return;
    }

    // Rotating
    if (execution.motion_mode == MissionMotionMode::Rotating) {
        const bool linear_motion_is_small = std::abs(measured_linear_velocity) <= parameters.supervisor.stopped_linear_velocity_tolerance;
        // If the robot is still moving linearly, wait for it to stop before rotating
        if (!linear_motion_is_small) {
            setMotionMode(execution, MissionMotionMode::WaitingForStop);
            return;
        }

        // Otherwise, continue rotating
        const double desired_yaw = desiredTravelYaw(active_segment);
        const double yaw_error = wrapAngle(desired_yaw - current_state.yaw);
        const bool yaw_is_aligned = std::abs(yaw_error) <= parameters.rotation_completion_tolerance;
        const bool angular_motion_is_small = std::abs(measured_angular_velocity) <= parameters.stopped_angular_velocity_tolerance;

        if (yaw_is_aligned && angular_motion_is_small) {
            setMotionMode(execution, MissionMotionMode::Tracking);
        }
        return;
    }

    // Tracking
    const StraightPath active_path = makeStraightPath(active_segment.start, active_segment.goal);
    execution.progress = updateProgress(active_path, current_state, execution.progress);

    const bool reached_segment_end = hasReachedSegmentEnd(active_segment, current_state, parameters.arrival_tolerance);
    if (!reached_segment_end) {
        return;
    }

    // Check for STOP
    const bool robot_is_stopped = isRobotStopped(measured_linear_velocity, measured_angular_velocity, parameters);
    const bool has_following_segment = execution.active_segment_index + 1U < execution.segments.size();

    if (active_segment.arrival_behavior == ArrivalBehavior::Stop && !robot_is_stopped) {
        return;
    }

    if (!has_following_segment) {
        if (!robot_is_stopped) {
            return;
        }

        execution.status = MissionExecutionStatus::Completed;
        execution.progress = active_path.length;
        execution.previous_mpc_decision.resize(0);
        return;
    }

    // Proceed to the next segment
    ++execution.active_segment_index;
    enterActiveSegment(execution, current_state, measured_linear_velocity, parameters);
}

void requestMissionEmergency(MissionExecutionState& execution)
{
    execution.status = MissionExecutionStatus::Emergency;
    execution.previous_mpc_decision.resize(0);
}

bool isCuttingRequested(const MissionExecutionState& execution) noexcept
{
    if (execution.status != MissionExecutionStatus::Running) {
        return false;
    }

    if (execution.active_segment_index >= execution.segments.size()) {
        return false;
    }

    return execution.segments[execution.active_segment_index].cutting;
}

void resetMissionExecution(MissionExecutionState& execution)
{
    execution = MissionExecutionState{};
}

} // namespace crawler_mpc_controller::core
