// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

struct MotorKinematics
{
    double track_separation{0.30};
    double gear_ratio{50.0};
    double sprocket_radius{0.04};
    // Skid-steer yaw-rate error: std = ratio * |estimated yaw rate|.
    double slip_yaw_rate_ratio{0.0};
    // [s] the driver's speed is the count difference over this window: the speed at t - window / 2.
    double encoder_velocity_window{0.0};
};

class MotorModel
{
public:
    using MeasurementVector = Eigen::Vector2d;
    using MeasurementCovariance = Eigen::Matrix2d;
    using MeasurementJacobian = Eigen::Matrix<double, 2, kStateSize>;

    explicit MotorModel(const MotorKinematics& parameters);

    MeasurementVector measurementVector(const MotorEncoderMeasurement& measurement) const;
    MeasurementCovariance measurementCovariance(const MotorEncoderMeasurement& measurement,
                                                const StateVector& state) const;
    
    // z = [v, r] at t - window / 2: v - a window / 2, r.
    MeasurementVector predictMeasurement(const StateVector& state) const;
    MeasurementJacobian jacobian() const;

    // One track: z = v -+ b/2 r (left -, right +), at t - window / 2.
    using TrackJacobian = Eigen::Matrix<double, 1, kStateSize>;
    // Variance: its rpm noise plus its share of the skid-steer yaw-rate error.
    TrackEncoderMeasurement trackMeasurement(const MotorEncoderMeasurement& measurement, TrackSide side,
                                             const StateVector& state) const;
    double predictTrack(const StateVector& state, TrackSide side) const;
    TrackJacobian trackJacobian(TrackSide side) const;

private:
    double rpmToTrackVelocityScale() const;
    MotorKinematics parameters_;
};

} // namespace crawler_estimator