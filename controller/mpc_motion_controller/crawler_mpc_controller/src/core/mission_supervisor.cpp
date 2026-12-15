// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>

#include "crawler_mpc_controller/core/mission_supervisor.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/reference.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

void validateParameters(const MissionSupervisorParameters& parameters)
{
    if (!std::isfinite(parameters.rotate_threshold) || parameters.rotate_threshold < 0.0) {
        throw std::invalid_argument("Rotate threshold must be finite and non-negative");
    }
    if (!std::isfinite(parameters.stopped_linear_velocity_tolerance) || parameters.stopped_linear_velocity_tolerance < 0.0) {
        throw std::invalid_argument("Stopped linear velocity tolerance must be finite and non-negative");
    }
}

void validateSegmentEndpoints(const MissionSegment& segment)
{
    if (!std::isfinite(segment.start.x) || !std::isfinite(segment.start.y) ||
        !std::isfinite(segment.goal.x) || !std::isfinite(segment.goal.y)) {
        throw std::invalid_argument("Mission segment endpoints must be finite.");
    }
}

} // namespace

double desiredTravelYaw(const MissionSegment& segment)
{
    validateSegmentEndpoints(segment);
    const StraightPath path = makeStraightPath(segment.start, segment.goal);

    double desired_yaw = path.heading;
    if (segment.travel_direction == TravelDirection::Backward) {
        desired_yaw += kPi;
    }

    return wrapAngle(desired_yaw);
}

SegmentEntryDecision decideSegmentEntry(const MissionSegment &segment, const State &current_state, double measured_linear_velocity, const MissionSupervisorParameters &parameters)
{
    validateParameters(parameters);

    if (!std::isfinite(current_state.yaw)) {
        throw std::invalid_argument("Current yaw must be finite.");
    }
    if (!std::isfinite(measured_linear_velocity)) {
        throw std::invalid_argument("Measured linear velocity must be finite.");
    }

    SegmentEntryDecision decision;
    decision.desired_yaw = desiredTravelYaw(segment);
    decision.yaw_error = wrapAngle(decision.desired_yaw - current_state.yaw);

    const bool rotation_required = std::abs(decision.yaw_error) > parameters.rotate_threshold;
    if (!rotation_required) {
        decision.action = SegmentEntryAction::Track;
        return decision;
    }

    const bool robot_is_stopped = std::abs(measured_linear_velocity) <= parameters.stopped_linear_velocity_tolerance;
    if (!robot_is_stopped) {
        decision.action = SegmentEntryAction::WaitForStop;
        return decision;
    }

    decision.action = SegmentEntryAction::Rotate;
    return decision;
}

std::vector<MissionSegment> stopAtInfeasiblePassTargets(std::vector<MissionSegment> segments,
    const MissionSupervisorParameters& parameters)
{
    validateParameters(parameters);

    for (std::size_t i = 0; i < segments.size(); ++i) {
        MissionSegment& segment = segments[i];

        if (segment.arrival_behavior != ArrivalBehavior::Pass) {
            continue;
        }

        if (i + 1 >= segments.size()) {
            segment.arrival_behavior = ArrivalBehavior::Stop;
            continue;
        }

        const MissionSegment& next_segment = segments[i + 1];
        const double heading_change = wrapAngle(desiredTravelYaw(next_segment) - desiredTravelYaw(segment));

        const bool direction_changes = next_segment.travel_direction != segment.travel_direction;
        const bool rotation_required = std::abs(heading_change) > parameters.rotate_threshold;

        if (direction_changes || rotation_required) {
            segment.arrival_behavior = ArrivalBehavior::Stop;
        }
    }

    return segments;
}

} // namespace crawler_mpc_controller::core
