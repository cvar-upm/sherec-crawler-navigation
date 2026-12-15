// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

struct SpecificForceParameters
{
    double gravity{9.778};                  // [m/s^2] read at rest
    double vibration_gain{3.0};             // vibration std / mean track speed [1/s]
    double half_track_separation{0.15};     // [m]
    Eigen::Vector3d sensor_position{Eigen::Vector3d::Zero()};  // [m] body frame
    double filter_tau{0.0};                 // [s] first-order low pass of the sensor: f at t - tau
};

// Specific force at an accelerometer, body frame: f = a - g.
class SpecificForceModel
{
public:
    using MeasurementVector = Eigen::Vector3d;
    using MeasurementCovariance = Eigen::Matrix3d;
    using MeasurementJacobian = Eigen::Matrix<double, 3, kStateSize>;

    explicit SpecificForceModel(const SpecificForceParameters& parameters = SpecificForceParameters{});

    // At t - filter_tau.
    MeasurementVector predictMeasurement(const StateVector& state) const;
    MeasurementJacobian jacobian(const StateVector& state) const;

    // Sensor noise + vibration.
    MeasurementCovariance measurementCovariance(const StateVector& state,
                                                const SpecificForceMeasurement& measurement) const;

    // Forward acceleration in a measurement [m/s^2].
    double forwardAcceleration(const StateVector& state, const SpecificForceMeasurement& measurement) const;

    // Mean absolute track speed |v -+ r * B / 2| [m/s].
    double meanTrackSpeed(const StateVector& state) const;

    const SpecificForceParameters& parameters() const { return parameters_; }

private:
    // At the state's time.
    MeasurementVector force(const StateVector& state) const;
    MeasurementJacobian forceJacobian(const StateVector& state) const;

    SpecificForceParameters parameters_;
};

} // namespace crawler_estimator
