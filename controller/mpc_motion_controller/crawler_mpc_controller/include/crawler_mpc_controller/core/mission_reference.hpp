// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <vector>

#include "crawler_mpc_controller/core/mission.hpp"
#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

struct SegmentReferenceParameters
{
    double forward_cruise_speed{0.08};
    double backward_cruise_speed{0.08};

    double maximum_deceleration{0.07};
};

std::vector<Reference> generateSegmentReferenceHorizon(const MissionSegment& segment, double current_progress, const SegmentReferenceParameters& parameters,
    double dt, std::size_t horizon_steps);

std::vector<Reference> generateMissionReferenceHorizon(const std::vector<MissionSegment>& segments, std::size_t active_segment_index,
    double current_progress, const SegmentReferenceParameters& parameters, double dt, std::size_t horizon_steps);

} // namespace crawler_mpc_controller::core
