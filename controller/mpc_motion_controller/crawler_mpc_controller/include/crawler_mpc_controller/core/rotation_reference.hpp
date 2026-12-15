// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <vector>

#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

struct RotationReferenceParameters
{
    double maximum_angular_velocity{0.18};
    double maximum_angular_deceleration{0.25};
};

// Return an angular velocity that can stop within the remaining yaw error.
double rotationBrakingVelocity(double yaw_error, const RotationReferenceParameters& parameters);

// Generate N + 1 references for an in-place rotation.
std::vector<Reference> generateRotationReferenceHorizon(const State& current_state, double desired_yaw, const RotationReferenceParameters& parameters,
    double dt, std::size_t horizon_steps);

} // namespace crawler_mpc_controller::core
