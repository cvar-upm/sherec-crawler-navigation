// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>

namespace crawler_estimator
{

// Source of a slip estimate.
enum class SlipSource : std::uint8_t
{
    kNone,
    kGyroYaw,           // detector, yaw channel
    kAccelerometer,     // detector, acceleration channel
    kOracleLabels,      // offline: truth labels
    kOracleVelocity,    // offline: truth slip velocities
    kFilter,            // slip filter
};

const char* toString(SlipSource source);

// Slip of both tracks: slip velocity = track speed - ground speed [m/s].
struct SlipEstimate
{
    double stamp{0.0};

    double left_probability{0.0};
    double right_probability{0.0};

    double left_velocity_mean{0.0};       // [m/s]
    double right_velocity_mean{0.0};
    double left_velocity_variance{0.0};   // [(m/s)^2]
    double right_velocity_variance{0.0};

    SlipSource source{SlipSource::kNone};

    // Slipping above this probability.
    static constexpr double kSlippingProbability = 0.5;
    bool leftSlipping() const { return left_probability > kSlippingProbability; }
    bool rightSlipping() const { return right_probability > kSlippingProbability; }
    bool anySlipping() const { return leftSlipping() || rightSlipping(); }
};

} // namespace crawler_estimator
