// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

// Wrap an angle to the range [-pi, pi].
double wrapAngle(double angle) noexcept;

// Predict the state after applying a constant input for dt seconds.
State propagate(const State& state, const Input& input, double dt) noexcept;

// Express the tracking error in the reference frame.
ErrorState trackingError(const State& state, const Reference& reference) noexcept;

// Linearize the tracking-error dynamics around the reference.
LinearModel linearize(const Reference& reference, double dt) noexcept;

} // namespace crawler_mpc_controller::core