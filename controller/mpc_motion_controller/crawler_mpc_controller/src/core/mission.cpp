// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>

#include "crawler_mpc_controller/core/mission.hpp"
#include "crawler_mpc_controller/core/reference.hpp"

namespace crawler_mpc_controller::core
{

std::vector<MissionSegment> buildMissionSegments(const State& initial_pose, const std::vector<MissionTarget>& targets)
{
    std::vector<MissionSegment> segments;
    segments.reserve(targets.size());

    State segment_start = initial_pose;

    TravelDirection active_direction = TravelDirection::Forward;

    bool active_cutting = false;

    for (const MissionTarget& target : targets) {
        MissionSegment segment;

        segment.start = segment_start;
        segment.goal = target.pose;

        segment.travel_direction = active_direction;
        segment.cutting = active_cutting;

        segment.arrival_behavior = target.arrival_behavior;
        segments.push_back(segment);

        // Next start point
        segment_start = target.pose;
        active_direction = target.direction_after_target;
        active_cutting = target.cutting_after_target;
    }

    return segments;
}

SegmentGeometry evaluateSegmentGeometry(const MissionSegment& segment, const State& state)
{
    const StraightPath path = makeStraightPath(segment.start, segment.goal);
    const double dx = state.x - path.start.x;
    const double dy = state.y - path.start.y;
    const double cos_heading = std::cos(path.heading);
    const double sin_heading = std::sin(path.heading);

    SegmentGeometry geometry;

    geometry.along = dx * cos_heading + dy * sin_heading;
    geometry.remaining = path.length - geometry.along;
    geometry.lateral = -dx * sin_heading + dy * cos_heading;

    return geometry;
}

bool hasReachedSegmentEnd(const MissionSegment &segment, const State &state, double arrival_tolerance)
{
    if (!std::isfinite(arrival_tolerance) || arrival_tolerance < 0.0) {
        throw std::invalid_argument("Arrival tolerance must be finite and non-negtive.");
    }

    const SegmentGeometry geometry = evaluateSegmentGeometry(segment, state);
    if (segment.arrival_behavior == ArrivalBehavior::Pass) {
        return geometry.remaining <= 0.0;
    }

    return geometry.remaining <= arrival_tolerance;
}

} // namespace crawler_mpc_controller::core
