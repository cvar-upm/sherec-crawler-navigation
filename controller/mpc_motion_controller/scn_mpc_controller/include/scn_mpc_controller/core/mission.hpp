// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <vector>

#include "scn_mpc_controller/core/types.hpp"

namespace scn_mpc_controller::core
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
    std::uint8_t tool_state_after_target{0};
};

struct MissionSegment
{
    State start{};
    State goal{};

    TravelDirection travel_direction{TravelDirection::Forward};
    std::uint8_t tool_state{0};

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

} // namespace scn_mpc_controller::core
