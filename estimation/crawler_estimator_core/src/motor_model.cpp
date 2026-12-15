// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/math.hpp"

#include <cmath>
#include <stdexcept>

namespace crawler_estimator
{

namespace
{

constexpr double kTwoPi = 2.0 * crawler_estimator::kPi;

} // namespace

MotorModel::MotorModel(const MotorKinematics& parameters) : parameters_(parameters)
{
    if (!std::isfinite(parameters_.track_separation) ||
        !std::isfinite(parameters_.gear_ratio) ||
        !std::isfinite(parameters_.sprocket_radius))
    {
        throw std::invalid_argument("MotorKinematics contains non-finite values");
    }

    if (parameters_.track_separation <= 0.0)
    {
        throw std::invalid_argument("Track separation must be positive");
    }

    if (parameters_.gear_ratio <= 0.0)
    {
        throw std::invalid_argument("Gear ratio must be positive");
    }

    if (parameters_.sprocket_radius <= 0.0)
    {
        throw std::invalid_argument("Sprocket radius must be positive");
    }

    if (!std::isfinite(parameters_.slip_yaw_rate_ratio) || parameters_.slip_yaw_rate_ratio < 0.0)
    {
        throw std::invalid_argument("Slip yaw-rate ratio must be finite and non-negative");
    }

    if (!std::isfinite(parameters_.encoder_velocity_window) || parameters_.encoder_velocity_window < 0.0)
    {
        throw std::invalid_argument("Encoder velocity window must be finite and non-negative");
    }
}

double MotorModel::rpmToTrackVelocityScale() const
{
    return (kTwoPi / 60.0) * parameters_.sprocket_radius / parameters_.gear_ratio;
}

MotorModel::MeasurementVector MotorModel::measurementVector(const MotorEncoderMeasurement& measurement) const
{
    const double scale = rpmToTrackVelocityScale();
    const double left_velocity = scale * measurement.left_rpm;
    const double right_velocity = scale * measurement.right_rpm;

    MeasurementVector result;

    result[0] = 0.5 * (left_velocity + right_velocity);
    result[1] = (right_velocity - left_velocity) / parameters_.track_separation;

    return result;
}

MotorModel::MeasurementCovariance MotorModel::measurementCovariance(const MotorEncoderMeasurement& measurement,
                                                                    const StateVector& state) const
{
    const double scale = rpmToTrackVelocityScale();
    Eigen::Matrix2d A;

    A << 0.5 * scale, 0.5 * scale,
         -scale / parameters_.track_separation, scale / parameters_.track_separation;

    Eigen::Matrix2d rpm_covariance = Eigen::Matrix2d::Zero();
    rpm_covariance(0, 0) = measurement.left_rpm_variance;
    rpm_covariance(1, 1) = measurement.right_rpm_variance;

    Eigen::Matrix2d covariance = A * rpm_covariance * A.transpose();
    const double slip_std = parameters_.slip_yaw_rate_ratio * std::abs(state[kYawRate]);
    covariance(1, 1) += slip_std * slip_std;
    return covariance;
}

MotorModel::MeasurementVector MotorModel::predictMeasurement(const StateVector& state) const
{
    return jacobian() * state;
}

MotorModel::MeasurementJacobian MotorModel::jacobian() const
{
    MeasurementJacobian H = MeasurementJacobian::Zero();
    H(0, kForwardVelocity) = 1.0;
    H(0, kForwardAcceleration) = -0.5 * parameters_.encoder_velocity_window;
    H(1, kYawRate) = 1.0;
    return H;
}

TrackEncoderMeasurement MotorModel::trackMeasurement(const MotorEncoderMeasurement& measurement, TrackSide side,
                                                     const StateVector& state) const
{
    const double scale = rpmToTrackVelocityScale();
    const bool left = side == TrackSide::kLeft;
    const double half_separation = 0.5 * parameters_.track_separation;
    const double slip_std = parameters_.slip_yaw_rate_ratio * std::abs(state[kYawRate]);

    TrackEncoderMeasurement result;
    result.stamp = measurement.stamp;
    result.side = side;
    result.track_velocity = scale * (left ? measurement.left_rpm : measurement.right_rpm);
    result.variance = scale * scale * (left ? measurement.left_rpm_variance : measurement.right_rpm_variance) +
                      half_separation * half_separation * slip_std * slip_std;
    return result;
}

double MotorModel::predictTrack(const StateVector& state, TrackSide side) const
{
    return trackJacobian(side).dot(state);
}

MotorModel::TrackJacobian MotorModel::trackJacobian(TrackSide side) const
{
    TrackJacobian H = TrackJacobian::Zero();
    H(0, kForwardVelocity) = 1.0;
    H(0, kForwardAcceleration) = -0.5 * parameters_.encoder_velocity_window;
    H(0, kYawRate) = (side == TrackSide::kLeft ? -0.5 : 0.5) * parameters_.track_separation;
    return H;
}

} // namespace crawler_estimator