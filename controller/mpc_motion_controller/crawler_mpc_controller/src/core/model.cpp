// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller/core/model.hpp"

#include <cmath>

namespace crawler_mpc_controller::core
{

double wrapAngle(const double angle) noexcept
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

State propagate(const State& state, const Input& input, const double dt) noexcept
{
    if (dt <= 0.0) {
        return state;
    }

    State predicted = state;
    predicted.x += input.linear_velocity * std::cos(state.yaw) * dt;
    predicted.y += input.linear_velocity * std::sin(state.yaw) * dt;
    predicted.yaw = wrapAngle(state.yaw + input.angular_velocity * dt);

    return predicted;
}

ErrorState trackingError(const State& state, const Reference& reference) noexcept
{
    const double dx = state.x - reference.state.x;
    const double dy = state.y - reference.state.y;

    const double cosine = std::cos(reference.state.yaw);
    const double sine = std::sin(reference.state.yaw);

    ErrorState error;

    error.along = cosine * dx + sine * dy;
    error.lateral = -sine * dx + cosine * dy;
    error.yaw = wrapAngle(state.yaw - reference.state.yaw);

    return error;
}

LinearModel linearize(const Reference& reference, const double dt) noexcept
{
    LinearModel model;

    if (dt <= 0.0) return model;

    const double reference_linear_velocity = reference.input.linear_velocity;
    const double reference_angular_velocity = reference.input.angular_velocity;

    // A = [1, dt * wr, 0; -dt * wr, 1, dt * vr; 0, 0, 1]
    model.A(0, 1) = dt * reference_angular_velocity;
    model.A(1, 0) = -dt * reference_angular_velocity;
    model.A(1, 2) = dt * reference_linear_velocity;
    // B = [dt, 0; 0, 0; 0, dt]
    model.B(0, 0) = dt;
    model.B(2, 1) = dt;

    return model;
}

}