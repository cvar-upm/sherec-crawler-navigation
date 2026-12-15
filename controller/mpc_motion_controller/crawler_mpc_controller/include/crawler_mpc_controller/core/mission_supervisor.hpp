// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

#include "crawler_mpc_controller/core/mission.hpp"

namespace crawler_mpc_controller::core
{

enum class SegmentEntryAction
{
    Track,
    WaitForStop,
    Rotate
};

struct MissionSupervisorParameters
{
    double rotate_threshold{0.22};
    double stopped_linear_velocity_tolerance{0.012};
};

struct SegmentEntryDecision
{
    SegmentEntryAction action{SegmentEntryAction::Track};
    double desired_yaw{0.0};
    double yaw_error{0.0};
};

// Calculate the robot yaw required to travel along the segment.
double desiredTravelYaw(const MissionSegment& segment);

// Decide whether the robot may track immediately, must stop first, or must rotate before tracking the segment.
SegmentEntryDecision decideSegmentEntry(const MissionSegment& segment, const State& current_state,
    double measured_linear_velocity, const MissionSupervisorParameters& params);

// Turn a PASS arrival into STOP when the robot cannot continue without stopping:
// the next segment needs an in-place rotation or a direction change, or there is no next segment.
std::vector<MissionSegment> stopAtInfeasiblePassTargets(std::vector<MissionSegment> segments,
    const MissionSupervisorParameters& parameters);

} // namespace crawler_mpc_controller::core
