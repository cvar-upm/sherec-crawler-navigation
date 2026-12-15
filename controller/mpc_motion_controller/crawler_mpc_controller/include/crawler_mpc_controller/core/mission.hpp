// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

enum class ArrivalBehavior
{
    Stop,
    Pass
};

enum class TravelDirection
{
    Forward,
    Backward
};

struct MissionTarget
{
    State pose{};

    ArrivalBehavior arrival_behavior{ArrivalBehavior::Stop};

    TravelDirection direction_after_target{TravelDirection::Forward};
    bool cutting_after_target{false};
};

struct MissionSegment
{
    State start{};
    State goal{};

    TravelDirection travel_direction{TravelDirection::Forward};
    bool cutting{false};

    ArrivalBehavior arrival_behavior{ArrivalBehavior::Stop};
};

struct SegmentGeometry
{
    double along{0.0};
    double remaining{0.0};
    double lateral{0.0};
};

std::vector<MissionSegment> buildMissionSegments(const State& initial_pose, const std::vector<MissionTarget>& targets);

SegmentGeometry evaluateSegmentGeometry(const MissionSegment& segment, const State& state);

bool hasReachedSegmentEnd(const MissionSegment& segment, const State& state, double arrival_tolerance);

} // namespace crawler_mpc_controller::core
