// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/inclinometer_model.hpp"

#include <cmath>
#include <stdexcept>

#include "crawler_estimator_core/process_model.hpp"

namespace crawler_estimator
{

namespace
{

InclinometerModel::MeasurementVector direction(const StateVector& state)
{
    const double yaw = state[kYawHull];
    const double inclination = state[kHullInclination];
    InclinometerModel::MeasurementVector predicted;

    predicted << std::sin(yaw) * std::sin(inclination),
                 std::cos(yaw) * std::sin(inclination),
                 std::cos(inclination);

    return predicted;
}

InclinometerModel::MeasurementJacobian directionJacobian(const StateVector& state)
{
    const double yaw = state[kYawHull];
    const double inclination = state[kHullInclination];

    InclinometerModel::MeasurementJacobian H = InclinometerModel::MeasurementJacobian::Zero();

    H(0, kYawHull) = std::cos(yaw) * std::sin(inclination);
    H(1, kYawHull) = -std::sin(yaw) * std::sin(inclination);
    H(2, kYawHull) = 0.0;

    H(0, kHullInclination) = std::sin(yaw) * std::cos(inclination);
    H(1, kHullInclination) = std::cos(yaw) * std::cos(inclination);
    H(2, kHullInclination) = -std::sin(inclination);

    return H;
}

} // namespace

InclinometerModel::MeasurementVector InclinometerModel::measurementVector(const InclinometerMeasurement& measurement)
{
    MeasurementVector direction(std::sin(measurement.angle_x), std::sin(measurement.angle_y),
                                std::sin(measurement.angle_z));

    // Normalise (the angles are slightly inconsistent).
    const double norm = direction.norm();
    if (!(norm > 0.5) || norm > 1.5) {
        throw std::invalid_argument("Inclinometer angles do not describe a direction");
    }
    return direction / norm;
}

InclinometerModel::TangentCovariance InclinometerModel::measurementCovariance(const InclinometerMeasurement& measurement)
{
    return measurement.direction_variance * TangentCovariance::Identity();
}

InclinometerModel::TangentBasis InclinometerModel::tangentBasis(const Eigen::Vector3d& direction)
{
    // Cross with the axis of the smallest component (never degenerate).
    Eigen::Index axis = 0;
    direction.cwiseAbs().minCoeff(&axis);

    const Eigen::Vector3d e1 = direction.cross(Eigen::Vector3d::Unit(axis)).normalized();
    const Eigen::Vector3d e2 = direction.cross(e1);

    TangentBasis basis;
    basis.row(0) = e1.transpose();
    basis.row(1) = e2.transpose();
    return basis;
}

InclinometerModel::MeasurementVector InclinometerModel::predictMeasurement(const StateVector& state,
                                                                          double filter_tau)
{
    return direction(ProcessModel::lagged(state, filter_tau));
}

InclinometerModel::MeasurementJacobian InclinometerModel::jacobian(const StateVector& state, double filter_tau)
{
    if (filter_tau == 0.0) return directionJacobian(state);
    return directionJacobian(ProcessModel::lagged(state, filter_tau)) * ProcessModel::laggedJacobian(state, filter_tau);
}

std::optional<double> InclinometerModel::yawFromMeasurement(const InclinometerMeasurement& measurement,
                                                            double min_in_plane)
{
    return yawFromDirection(measurementVector(measurement), min_in_plane);
}

std::optional<double> InclinometerModel::yawFromDirection(const Eigen::Vector3d& direction, double min_in_plane)
{
    const double norm = direction.norm();
    if (!(norm > 0.0) || std::hypot(direction.x(), direction.y()) < min_in_plane * norm) {
        return std::nullopt;
    }

    return std::atan2(direction.x(), direction.y());
}

}