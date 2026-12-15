// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller/core/reference.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace crawler_mpc_controller::core
{

namespace
{

constexpr double kMinimumPathLength = 1.0e-9;

} // namespace

StraightPath makeStraightPath(const State& start, const State& goal)
{
    const double dx = goal.x - start.x;
    const double dy = goal.y - start.y;

    const double length = std::hypot(dx, dy);

    if (length < kMinimumPathLength) {
        throw std::invalid_argument("Straight path must have non-zero length.");
    }

    StraightPath path;

    path.start = start;
    path.goal = goal;
    path.heading = std::atan2(dy, dx);
    path.length = length;

    return path;
}

Reference referenceAt(const StraightPath& path, const double progress, const double linear_velocity) noexcept
{
    const double clamped_progress = std::clamp(progress, 0.0, path.length);

    Reference reference;

    reference.state.x = path.start.x + clamped_progress * std::cos(path.heading);
    reference.state.y = path.start.y + clamped_progress * std::sin(path.heading);
    reference.state.yaw = path.heading;

    reference.input.linear_velocity = clamped_progress < path.length ? linear_velocity : 0.0;
    reference.input.angular_velocity = 0.0;

    return reference;
}

double projectProgress(const StraightPath& path, const State& state) noexcept
{
    const double dx = state.x - path.start.x;
    const double dy = state.y - path.start.y;

    const double raw_progress = dx * std::cos(path.heading) + dy * std::sin(path.heading);

    return std::clamp(raw_progress, 0.0, path.length);
}

double updateProgress(const StraightPath& path, const State& state, const double previous_progress) noexcept
{
    const double clamped_previous = std::clamp(previous_progress, 0.0, path.length);
    const double projected_progress = projectProgress(path, state);

    return std::max(clamped_previous, projected_progress);
}

std::vector<Reference> generateReferenceHorizon(const StraightPath& path, const double current_progress,
    const double linear_velocity, const double dt, const std::size_t horizon_steps)
{
    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive.");
    }

    if (linear_velocity < 0.0) {
        throw std::invalid_argument("Linear velocity must be non-negative.");
    }

    const double clamped_progress = std::clamp(current_progress, 0.0, path.length);
    std::vector<Reference> references;
    references.reserve(horizon_steps + 1);

    for (std::size_t i = 0; i <= horizon_steps; ++i) {
        const double progress = clamped_progress + i * linear_velocity * dt;
        references.push_back(referenceAt(path, progress, linear_velocity));
    }

    return references;
}

double brakingSpeed(const double remaining_distance, const double cruise_velocity, const double maximum_deceleration)
{
    if (cruise_velocity < 0.0) {
        throw std::invalid_argument("Cruise velocity must be non-negative.");
    }

    if (maximum_deceleration <= 0.0) {
        throw std::invalid_argument("Maximum deceleration must be positive.");
    }

    if (remaining_distance <= 0.0) {
        return 0.0;
    }

    // v = sqrt(2 * a * d)
    const double stopping_speed = std::sqrt(2.0 * maximum_deceleration * remaining_distance);
    return std::min(stopping_speed, cruise_velocity);
}

std::vector<Reference> generateBrakingReferenceHorizon(const StraightPath& path, const double current_progress,
    const double cruise_velocity, const double maximum_deceleration, const double dt, const std::size_t horizon_steps)
{
    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive.");
    }

    if (cruise_velocity < 0.0) {
        throw std::invalid_argument("Cruise velocity must be non-negative.");
    }

    if (maximum_deceleration <= 0.0) {
        throw std::invalid_argument("Maximum deceleration must be positive.");
    }

    double progress = std::clamp(current_progress, 0.0, path.length);
    std::vector<Reference> references;
    references.reserve(horizon_steps + 1);

    for (std::size_t i = 0; i <= horizon_steps; ++i) {
        const double remaining_distance = path.length - progress;
        const double velocity = brakingSpeed(remaining_distance, cruise_velocity, maximum_deceleration);
        references.push_back(referenceAt(path, progress, velocity));
        progress = std::min(progress + velocity * dt, path.length);
    }

    return references;
}

} // namespace crawler_mpc_controller::core