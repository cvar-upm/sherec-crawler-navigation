// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_mpc_controller/core/types.hpp"

#include <cstddef>
#include <vector>

namespace crawler_mpc_controller::core
{

struct StraightPath
{
    State start{};
    State goal{};

    double heading{0.0};
    double length{0.0};
};

// Construct the geometry of a non-zero-length straight path.
StraightPath makeStraightPath(const State& start, const State& goal);

// Return the reference at a distance along the path.
Reference referenceAt(const StraightPath& path, double progress, double linear_velocity) noexcept;

// Project the robot position onto the path.
double projectProgress(const StraightPath& path, const State& state) noexcept;

// Update path progress without allowing it to move backwards.
double updateProgress(const StraightPath& path, const State& state, double previous_progress) noexcept;

// Generate references from the current progress over the prediction horizon.
std::vector<Reference> generateReferenceHorizon(const StraightPath& path, double current_progress, double linear_velocity,
    double dt, std::size_t horizon_steps);

// Return the maximum speed that can stop within the remaining distance.
double brakingSpeed(double remaining_distance, double cruise_velocity, double maximum_deceleration);

// Generate a stopping reference horizon.
std::vector<Reference> generateBrakingReferenceHorizon(const StraightPath& path, double current_progress,
    double cruise_velocity, double maximum_deceleration, double dt, std::size_t horizon_steps);

} // namespace crawler_mpc_controller::core