// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "crawler_mpc_controller/core/rotation_reference.hpp"
#include "crawler_mpc_controller/core/model.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

constexpr double kAngularErrorTolerance = 1.0e-12;

void validateRotationParameters(const RotationReferenceParameters& parameters)
{
    if (!std::isfinite(parameters.maximum_angular_velocity) || parameters.maximum_angular_velocity <= 0.0) {
        throw std::invalid_argument("Maximum angular velocity must be finite and positive");
    }
    if (!std::isfinite(parameters.maximum_angular_deceleration) || parameters.maximum_angular_deceleration <= 0.0) {
        throw std::invalid_argument("Maximum angular deceleration must be finite and positive");
    }
}

void validateRotationInput(const State& current_state, const double desired_yaw, const double dt)
{
    if (!std::isfinite(current_state.x) || !std::isfinite(current_state.y) || !std::isfinite(current_state.yaw)) {
        throw std::invalid_argument("Current state must be finite");
    }
    if (!std::isfinite(desired_yaw)) {
        throw std::invalid_argument("Desired yaw must be finite");
    }
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Time step must be finite and positive");
    }
}

} // namespace

double rotationBrakingVelocity(const double yaw_error, const RotationReferenceParameters& parameters)
{
    validateRotationParameters(parameters);

    if (!std::isfinite(yaw_error)) {
        throw std::invalid_argument("Yaw error must be finite");
    }
    if (std::abs(yaw_error) < kAngularErrorTolerance) {
        return 0.0;
    }

    const double braking_velocity = std::sqrt(2.0 * parameters.maximum_angular_deceleration * std::abs(yaw_error));
    const double velocity_magnitude = std::min(parameters.maximum_angular_velocity, braking_velocity);
    return std::copysign(velocity_magnitude, yaw_error);
}


std::vector<Reference> generateRotationReferenceHorizon(const State& current_state, const double desired_yaw,
    const RotationReferenceParameters& parameters, const double dt, const std::size_t horizon_steps)
{
    validateRotationParameters(parameters);
    validateRotationInput(current_state, desired_yaw, dt);

    const double wrapped_desired_yaw = wrapAngle(desired_yaw);
    double reference_yaw = wrapAngle(current_state.yaw);

    std::vector<Reference> references;
    references.reserve(horizon_steps + 1);

    for (std::size_t i = 0; i <= horizon_steps; ++i) {
        const double yaw_error = wrapAngle(wrapped_desired_yaw - reference_yaw);
        double angular_velocity = rotationBrakingVelocity(yaw_error, parameters);
        const double maximum_one_step_velocity = std::abs(yaw_error) / dt;

        if (std::abs(angular_velocity) > maximum_one_step_velocity) {
            angular_velocity = std::copysign(maximum_one_step_velocity, yaw_error);
        }

        Reference reference;

        reference.state.x = current_state.x;
        reference.state.y = current_state.y;
        reference.state.yaw = reference_yaw;
        reference.input.linear_velocity = 0.0;
        reference.input.angular_velocity = angular_velocity;

        references.push_back(reference);

        if (i == horizon_steps)
            continue;

        const double yaw_step = angular_velocity * dt;
        const bool reaches_target_this_step = std::abs(yaw_step) >= std::abs(yaw_error);

        if (reaches_target_this_step)
            reference_yaw = wrapped_desired_yaw;
        else
            reference_yaw = wrapAngle(reference_yaw + yaw_step);
    }

    return references;
}

} // namespace crawler_mpc_controller::core
