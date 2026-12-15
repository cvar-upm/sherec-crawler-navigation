// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/estimator_state.hpp"

namespace crawler_estimator
{

struct ProcessNoise
{
    // Continuous white noise densities.
    double forward_jerk_std{5.0};         // [m/s^3/sqrt(Hz)]
    double yaw_acceleration_std{0.1};     // [rad/s^2/sqrt(Hz)]
    double gyro_bias_walk_std{1.0e-4};    // [rad/s/sqrt(s)]
    double inclination_walk_std{1.0e-4};  // [rad/sqrt(s)]
    // Downhill slide while turning on a slope (skid steering), what TurnSlide leaves: position noise in the
    // plane per turned angle, turn_slide_std * sin^2(inclination) [m/sqrt(rad)].
    double turn_slide_std{0.0};           // [m/sqrt(rad)] on a vertical wall
};

// Downhill slide while turning on a slope (skid steering), the mean: per turned angle and sin(inclination),
// the downhill direction split along and across the tracks (simulator: independent of the turn rate, the turn
// direction and the forward speed). Zero = off. The turned angle is that of sqrt(r^2 + r0^2) - r0, so the yaw
// rate noise at standstill does not slide.
struct TurnSlide
{
    double along{0.0};                    // [m/rad] facing up or down a vertical wall
    double across{0.0};                   // [m/rad] facing sideways
    double rate_deadband{0.0};            // r0 [rad/s]
    // Scale of turn_slide_std (ProcessNoise): the coefficients' uncertainty (e.g. a context out of range).
    double noise_scale{1.0};
};

class ProcessModel
{
    public:
        static StateVector propagate(const StateVector& state, const double dt, const TurnSlide& slide = {});
        static StateCovariance jacobian(const StateVector& state, const double dt, const TurnSlide& slide = {});
        static StateCovariance processNoise(const StateVector& state, double dt, const ProcessNoise& noise,
                                            const TurnSlide& slide = {});

        // State `lag` earlier (sensor filters: a moving average over W outputs the state at t - W/2,
        // a first-order low pass of time constant tau about the state at t - tau).
        static StateVector lagged(const StateVector& state, double lag);
        // d state / dt (constant forward acceleration and yaw rate).
        static StateVector derivative(const StateVector& state, const TurnSlide& slide = {});
        static StateCovariance laggedJacobian(const StateVector& state, double lag);
};

} // namespace crawler_estimator