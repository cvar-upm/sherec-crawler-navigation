// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/specific_force_model.hpp"

#include <cmath>
#include <stdexcept>

#include "crawler_estimator_core/process_model.hpp"

namespace crawler_estimator
{

SpecificForceModel::SpecificForceModel(const SpecificForceParameters& parameters) : parameters_(parameters)
{
    if (!(parameters_.gravity > 0.0) || !(parameters_.vibration_gain >= 0.0) ||
        !(parameters_.half_track_separation > 0.0) ||
        !parameters_.sensor_position.allFinite() || !(parameters_.filter_tau >= 0.0) ||
        !std::isfinite(parameters_.filter_tau))
    {
        throw std::invalid_argument("Invalid SpecificForceParameters");
    }
}

SpecificForceModel::MeasurementVector SpecificForceModel::predictMeasurement(const StateVector& state) const
{
    if (parameters_.filter_tau == 0.0) return force(state);
    return force(ProcessModel::lagged(state, parameters_.filter_tau));
}

SpecificForceModel::MeasurementJacobian SpecificForceModel::jacobian(const StateVector& state) const
{
    if (parameters_.filter_tau == 0.0) return forceJacobian(state);
    return forceJacobian(ProcessModel::lagged(state, parameters_.filter_tau)) *
           ProcessModel::laggedJacobian(state, parameters_.filter_tau);
}

SpecificForceModel::MeasurementVector SpecificForceModel::force(const StateVector& state) const
{
    const double g = parameters_.gravity;
    const double yaw = state[kYawHull];
    const double inclination = state[kHullInclination];
    const double v = state[kForwardVelocity];
    const double r = state[kYawRate];
    const Eigen::Vector3d& p = parameters_.sensor_position;

    MeasurementVector f;
    f << state[kForwardAcceleration] + g * std::sin(yaw) * std::sin(inclination) - r * r * p.x(),
         v * r + g * std::cos(yaw) * std::sin(inclination) - r * r * p.y(),
         g * std::cos(inclination);
    return f;
}

SpecificForceModel::MeasurementJacobian SpecificForceModel::forceJacobian(const StateVector& state) const
{
    const double g = parameters_.gravity;
    const double yaw = state[kYawHull];
    const double inclination = state[kHullInclination];
    const double v = state[kForwardVelocity];
    const double r = state[kYawRate];
    const Eigen::Vector3d& p = parameters_.sensor_position;

    MeasurementJacobian H = MeasurementJacobian::Zero();

    H(0, kYawHull) = g * std::cos(yaw) * std::sin(inclination);
    H(1, kYawHull) = -g * std::sin(yaw) * std::sin(inclination);

    H(0, kHullInclination) = g * std::sin(yaw) * std::cos(inclination);
    H(1, kHullInclination) = g * std::cos(yaw) * std::cos(inclination);
    H(2, kHullInclination) = -g * std::sin(inclination);

    H(1, kForwardVelocity) = r;
    H(0, kForwardAcceleration) = 1.0;

    H(0, kYawRate) = -2.0 * r * p.x();
    H(1, kYawRate) = v - 2.0 * r * p.y();

    return H;
}

double SpecificForceModel::forwardAcceleration(const StateVector& state,
                                               const SpecificForceMeasurement& measurement) const
{
    StateVector without_acceleration = state;
    without_acceleration[kForwardAcceleration] = 0.0;
    return measurement.specific_force.x() - predictMeasurement(without_acceleration).x();
}

double SpecificForceModel::meanTrackSpeed(const StateVector& state) const
{
    const double v = state[kForwardVelocity];
    const double r_half = state[kYawRate] * parameters_.half_track_separation;
    return 0.5 * (std::abs(v - r_half) + std::abs(v + r_half));
}

SpecificForceModel::MeasurementCovariance SpecificForceModel::measurementCovariance(
    const StateVector& state, const SpecificForceMeasurement& measurement) const
{
    const double vibration_std = parameters_.vibration_gain * meanTrackSpeed(state);
    return (measurement.variance + vibration_std * vibration_std) * MeasurementCovariance::Identity();
}

} // namespace crawler_estimator
