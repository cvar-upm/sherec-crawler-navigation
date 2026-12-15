// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "crawler_mpc_controller/core/mission_reference.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/reference.hpp"
#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct MissionCursor
{
    std::size_t segment_index{0};
    double progress{0.0};
    bool finished{false};
};

void validateParameters(const SegmentReferenceParameters& parameters, const double dt)
{
    if (!std::isfinite(parameters.forward_cruise_speed) || parameters.forward_cruise_speed <= 0.0){
        throw std::invalid_argument("Forward cruise speed must be finite and positive.");
    }
    if (!std::isfinite(parameters.backward_cruise_speed) || parameters.backward_cruise_speed <= 0.0) {
        throw std::invalid_argument("Backward cruise speed must be finite and positive.");
    }
    if (!std::isfinite(parameters.maximum_deceleration) || parameters.maximum_deceleration <= 0.0) {
        throw std::invalid_argument("Maximum deceleration must be finite and positive.");
    }
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Time step must be finite and positive.");
    }
}

double cruiseSpeedMagnitude(const MissionSegment& segment, const SegmentReferenceParameters& parameters)
{
    if (segment.travel_direction == TravelDirection::Backward) {
        return parameters.backward_cruise_speed;
    }

    return parameters.forward_cruise_speed;
}

void applyTravelDirection(Reference& reference, const TravelDirection direction)
{
    if (direction != TravelDirection::Backward) {
        return;
    }

    reference.state.yaw = wrapAngle(reference.state.yaw + kPi);
    reference.input.linear_velocity = -reference.input.linear_velocity;
}

void applyTravelDirection(std::vector<Reference>& references, const TravelDirection direction)
{
    for (Reference& reference : references) {
        applyTravelDirection(reference, direction);
    }
}

std::vector<Reference> generatePassHorizon(const StraightPath& path, const double current_progress, const double cruise_speed,
    const double dt, const std::size_t horizon_steps)
{
    double progress = std::clamp(current_progress, 0.0, path.length);
    std::vector<Reference> references;
    references.reserve(horizon_steps + 1);

    for (std::size_t i = 0; i <= horizon_steps; ++i) {
        Reference reference;

        reference.state.x = path.start.x + progress * std::cos(path.heading);
        reference.state.y = path.start.y + progress * std::sin(path.heading);
        reference.state.yaw = path.heading;

        reference.input.linear_velocity = cruise_speed;
        reference.input.angular_velocity = 0.0;

        references.push_back(reference);

        progress += cruise_speed * dt;
    }
    return references;
}

void validateSegmentChain(const std::vector<MissionSegment>& segments, const std::size_t active_segment_index)
{
    constexpr double kContinuityTolerance = 1.0e-9;

    if (segments.empty()) {
        throw std::invalid_argument("Mission must contain at least one segment.");
    }
    if (active_segment_index >= segments.size()) {
        throw std::out_of_range("Active segment index is out of range.");
    }

    for (std::size_t i = active_segment_index; i < segments.size(); ++i) {
        static_cast<void>(makeStraightPath(segments[i].start, segments[i].goal));

        if (i + 1 >= segments.size()) {
            continue;
        }

        const double gap = std::hypot(segments[i].goal.x - segments[i + 1].start.x, segments[i].goal.y - segments[i + 1].start.y);
        if (gap > kContinuityTolerance) {
            throw std::invalid_argument("Mission segments must form a continuous chain.");
        }
    }
}

double speedMagnitudeAt(const MissionSegment& segment, const StraightPath& path, const double progress, const SegmentReferenceParameters& parameters)
{
    const double cruise_speed = cruiseSpeedMagnitude(segment, parameters);
    if (segment.arrival_behavior == ArrivalBehavior::Pass) {
        return cruise_speed;
    }

    const double remaining = std::max(0.0, path.length - progress);
    return brakingSpeed(remaining, cruise_speed, parameters.maximum_deceleration);
}

Reference referenceAtCursor(const MissionCursor& cursor, const std::vector<MissionSegment>& segments, const SegmentReferenceParameters& parameters)
{
    const MissionSegment& segment = segments[cursor.segment_index];
    const StraightPath path = makeStraightPath(segment.start, segment.goal);
    const double progress = std::clamp(cursor.progress, 0.0, path.length);

    Reference reference;
    reference.state.x = path.start.x + progress * std::cos(path.heading);
    reference.state.y = path.start.y + progress * std::sin(path.heading);
    reference.state.yaw = path.heading;

    reference.input.linear_velocity = cursor.finished ? 0.0 : speedMagnitudeAt(segment, path, progress, parameters);
    reference.input.angular_velocity = 0.0;

    applyTravelDirection(reference, segment.travel_direction);
    return reference;
}

void advanceMissionCursor(MissionCursor& cursor, const std::vector<MissionSegment>& segments, const SegmentReferenceParameters& parameters, const double dt)
{
    constexpr double kTimeTolerance = 1.0e-12;

    double remaining_time = dt;

    while (remaining_time > kTimeTolerance && !cursor.finished) {
        const MissionSegment& segment = segments[cursor.segment_index];
        const StraightPath path = makeStraightPath(segment.start, segment.goal);

        cursor.progress = std::clamp(cursor.progress, 0.0, path.length);
        const double remaining_distance = std::max(0.0, path.length - cursor.progress);
        const double speed = speedMagnitudeAt(segment, path, cursor.progress, parameters);

        if (speed <= 0.0)
            return;

        if (segment.arrival_behavior == ArrivalBehavior::Stop) {
            cursor.progress = std::min(cursor.progress + speed * remaining_time, path.length);
            return;
        }

        const double time_to_segment_end = remaining_distance / speed;
        if (time_to_segment_end > remaining_time) {
            cursor.progress += speed * remaining_time;
            return;
        }

        cursor.progress = path.length;
        remaining_time -= time_to_segment_end;

        if (cursor.segment_index + 1 >= segments.size()) {
            cursor.finished = true;
            return;
        }

        ++cursor.segment_index;
        cursor.progress = 0.0;
    }
}

} // namespace

std::vector<Reference> generateSegmentReferenceHorizon(const MissionSegment& segment, const double current_progress, const SegmentReferenceParameters& parameters,
    const double dt, const std::size_t horizon_steps)
{
    validateParameters(parameters, dt);
    const StraightPath path = makeStraightPath(segment.start, segment.goal);
    const double cruise_speed = cruiseSpeedMagnitude(segment, parameters);
    std::vector<Reference> references;

    if (segment.arrival_behavior == ArrivalBehavior::Stop) {
        references = generateBrakingReferenceHorizon(path, current_progress, cruise_speed, parameters.maximum_deceleration, dt, horizon_steps);
    } else {
        references = generatePassHorizon(path, current_progress, cruise_speed, dt, horizon_steps);
    }

    applyTravelDirection(references, segment.travel_direction);
    return references;
}

std::vector<Reference> generateMissionReferenceHorizon(const std::vector<MissionSegment>& segments, const std::size_t active_segment_index,
    const double current_progress, const SegmentReferenceParameters& parameters, const double dt, const std::size_t horizon_steps)
{
    validateParameters(parameters, dt);
    validateSegmentChain(segments, active_segment_index);

    if (!std::isfinite(current_progress)) {
        throw std::invalid_argument("Current progress is not finite.");
    }

    const StraightPath active_path = makeStraightPath(segments[active_segment_index].start, segments[active_segment_index].goal);

    MissionCursor cursor;
    cursor.segment_index = active_segment_index;
    cursor.progress = std::clamp(current_progress, 0.0, active_path.length);

    while (cursor.progress >= active_path.length && segments[cursor.segment_index].arrival_behavior == ArrivalBehavior::Pass) {
        if (cursor.segment_index + 1 >= segments.size()) {
            cursor.finished = true;
            break;
        }
        ++cursor.segment_index;
        cursor.progress = 0.0;

        const StraightPath next_path = makeStraightPath(segments[cursor.segment_index].start, segments[cursor.segment_index].goal);
        if (cursor.progress < next_path.length)
            break;
    }

    std::vector<Reference> references;
    references.reserve(horizon_steps + 1);

    for (std::size_t i = 0; i <= horizon_steps; ++i) {
        references.push_back(referenceAtCursor(cursor, segments, parameters));
        if (i < horizon_steps)
            advanceMissionCursor(cursor, segments, parameters, dt);
    }

    return references;
}

} // namespace crawler_mpc_controller::core
