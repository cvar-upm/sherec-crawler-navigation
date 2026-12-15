// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <optional>

#include <Eigen/Core>

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

class InclinometerModel
{

public:
    // Gravity direction (unit vector).
    using MeasurementVector = Eigen::Vector3d;
    using MeasurementJacobian = Eigen::Matrix<double, 3, kStateSize>;

    // 2D residual in the tangent plane.
    using TangentBasis = Eigen::Matrix<double, 2, 3>;
    using TangentVector = Eigen::Vector2d;
    using TangentCovariance = Eigen::Matrix2d;
    using TangentJacobian = Eigen::Matrix<double, 2, kStateSize>;

    static MeasurementVector measurementVector(const InclinometerMeasurement& measurement);
    static TangentCovariance measurementCovariance(const InclinometerMeasurement& measurement);

    // Orthonormal basis perpendicular to `direction`.
    static TangentBasis tangentBasis(const Eigen::Vector3d& direction);
    // At t - filter_tau (first-order low pass of the sensor).
    static MeasurementVector predictMeasurement(const StateVector& state, double filter_tau = 0.0);
    static MeasurementJacobian jacobian(const StateVector& state, double filter_tau = 0.0);

    // Yaw from a stationary measurement; empty on a floor or ceiling.
    static std::optional<double> yawFromMeasurement(const InclinometerMeasurement& measurement,
                                                    double min_in_plane = 0.3);

    // The same from a specific force vector.
    static std::optional<double> yawFromDirection(const Eigen::Vector3d& direction, double min_in_plane = 0.3);
};

} // namespace crawler_estimator