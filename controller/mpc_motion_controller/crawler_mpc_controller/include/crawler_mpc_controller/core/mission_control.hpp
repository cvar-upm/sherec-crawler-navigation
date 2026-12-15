// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/mission_executor.hpp"
#include "crawler_mpc_controller/core/mission_reference.hpp"
#include "crawler_mpc_controller/core/rotation_reference.hpp"

namespace crawler_mpc_controller::core
{

struct MissionControlParameters
{
    MissionExecutionParameters execution{};

    SegmentReferenceParameters tracking_reference{};
    RotationReferenceParameters rotation_reference{};

    LqrWeights tracking_weights{};
    LqrWeights rotation_weights{};

    ControlLimits tracking_limits{};
    ControlLimits rotation_limits{0.0, 0.0, 0.18}; // rad/s
    AccelerationLimits acceleration_limits{};

    BoxQpOptions qp_options{};

    double dt{0.02};
    std::size_t horizon_steps{20U};
};

struct MissionControlResult
{
    Input command{};

    bool cutting_requested{false};

    bool qp_attempted{false};
    bool qp_converged{false};
    std::size_t qp_iterations{0U};
};

// Execute one mission_control cycle.
MissionControlResult stepMissionControl(MissionExecutionState& execution, const State& current_state, double measured_linear_velocity,
    double measured_angular_velocity, const MissionControlParameters& parameters);

} // namespace crawler_mpc_controller::core
