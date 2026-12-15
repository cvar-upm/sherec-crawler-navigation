// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/gyro_model.hpp"
#include "crawler_estimator_core/inclinometer_model.hpp"
#include "crawler_estimator_core/math.hpp"

#include <stdexcept>
#include <cmath>
#include <Eigen/Cholesky>

namespace crawler_estimator
{

PlanarHullEkf::PlanarHullEkf(const ProcessNoise& process_noise, const MotorKinematics& motor_kinematics,
                             const SpecificForceParameters& specific_force, double specific_force_gate,
                             int specific_force_gate_patience, const SpecificForceParameters& imu_specific_force,
                             const TurnSlide& turn_slide)
: process_noise_(process_noise), turn_slide_(turn_slide), motor_model_(motor_kinematics), specific_force_model_(specific_force),
  specific_force_gate_(specific_force_gate), specific_force_gate_patience_(specific_force_gate_patience),
  imu_specific_force_model_(imu_specific_force)
{
    if (!(specific_force_gate_ >= 0.0)) {
        throw std::invalid_argument("specific_force_gate must be >= 0");
    }
    if (specific_force_gate_patience_ < 1) {
        throw std::invalid_argument("specific_force_gate_patience must be >= 1");
    }
}

void PlanarHullEkf::reset(double stamp, const StateVector& initial_mean, const StateCovariance& initial_covariance)
{
    state_.stamp = stamp;
    state_.mean = initial_mean;
    state_.covariance = initial_covariance;
    specific_force_rejections_ = 0;
    imu_specific_force_rejections_ = 0;
    initialized_ = true;
}

void PlanarHullEkf::predict(double stamp)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before predict");
    }

    const double dt = stamp - state_.stamp;

    if (dt < 0.0){
        throw std::invalid_argument("prediction timestamp is older than filter state");
    }

    if (dt == 0.0) return;

    const StateVector previous_mean = state_.mean;
    const StateCovariance F = ProcessModel::jacobian(previous_mean, dt, turn_slide_);
    const StateCovariance Q = ProcessModel::processNoise(previous_mean, dt, process_noise_, turn_slide_);

    state_.mean = ProcessModel::propagate(previous_mean, dt, turn_slide_);
    state_.covariance = F * state_.covariance * F.transpose() + Q;
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    state_.stamp = stamp;
}

void PlanarHullEkf::processGyroscope(const GyroscopeMeasurement& measurement)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }

    if (!std::isfinite(measurement.stamp) ||
        !std::isfinite(measurement.angular_velocity_z) ||
        !std::isfinite(measurement.variance))
    {
        throw std::invalid_argument("GyroscopeMeasurement contains non-finite values");
    }

    if (measurement.variance <= 0.0){
        throw std::invalid_argument("GyroscopeMeasurement variance must be positive");
    }

    predict(measurement.stamp);

    const auto H = GyroscopeModel::jacobian();
    const double predicted_measurement = GyroscopeModel::predictMeasurement(state_.mean);
    const double innovation = measurement.angular_velocity_z - predicted_measurement;
    const double innovation_variance = (H * state_.covariance * H.transpose())(0, 0) + measurement.variance;

    if (!std::isfinite(innovation_variance) || innovation_variance <= 0.0) {
        throw std::runtime_error("Innovation variance is non-finite or non-positive");
    }

    const Eigen::Matrix<double, kStateSize, 1> kalman_gain = state_.covariance * H.transpose() / innovation_variance;
    state_.mean += kalman_gain * innovation;

    const StateCovariance identity = StateCovariance::Identity();
    const StateCovariance correction = identity - kalman_gain * H;
    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * measurement.variance * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    normalizeHullSide();
}

void PlanarHullEkf::processZeroYawRate(double variance)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }
    if (!(variance > 0.0) || !std::isfinite(variance)) {
        throw std::invalid_argument("zero yaw rate variance must be positive");
    }

    const double innovation = -state_.mean[kYawRate];
    const double innovation_variance = state_.covariance(kYawRate, kYawRate) + variance;
    const Eigen::Matrix<double, kStateSize, 1> kalman_gain = state_.covariance.col(kYawRate) / innovation_variance;
    state_.mean += kalman_gain * innovation;

    Eigen::Matrix<double, 1, kStateSize> H = Eigen::Matrix<double, 1, kStateSize>::Zero();
    H(0, kYawRate) = 1.0;
    const StateCovariance correction = StateCovariance::Identity() - kalman_gain * H;
    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * variance * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());
}

void PlanarHullEkf::processMotorEncoder(const MotorEncoderMeasurement& measurement)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }

    if (!std::isfinite(measurement.stamp) ||
        !std::isfinite(measurement.left_rpm) ||
        !std::isfinite(measurement.right_rpm) ||
        !std::isfinite(measurement.left_rpm_variance) ||
        !std::isfinite(measurement.right_rpm_variance))
    {
        throw std::invalid_argument("MotorEncoderMeasurement contains non-finite values");
    }

    if (measurement.left_rpm_variance <= 0.0 || measurement.right_rpm_variance <= 0.0){
        throw std::invalid_argument("MotorEncoderMeasurement variances must be positive");
    }

    predict(measurement.stamp);

    const MotorModel::MeasurementVector measured = motor_model_.measurementVector(measurement);
    const MotorModel::MeasurementVector predicted = motor_model_.predictMeasurement(state_.mean);
    const MotorModel::MeasurementVector innovation = measured - predicted;
    // Innovation covariance S = H * P * H^T + R
    const MotorModel::MeasurementJacobian H = motor_model_.jacobian();
    const MotorModel::MeasurementCovariance R = motor_model_.measurementCovariance(measurement, state_.mean);
    const MotorModel::MeasurementCovariance S = H * state_.covariance * H.transpose() + R;
    Eigen::LDLT<MotorModel::MeasurementCovariance> solver(S);

    if (solver.info() != Eigen::Success || !solver.isPositive()) {
        throw std::runtime_error("Innovation covariance is non-positive definite");
    }

    // Solve S * X = H * P, then K = X^T.
    const Eigen::Matrix<double, 2, kStateSize> solved = solver.solve(H * state_.covariance);
    const Eigen::Matrix<double, kStateSize, 2> kalman_gain = solved.transpose();

    state_.mean += kalman_gain * innovation;

    const StateCovariance identity = StateCovariance::Identity();
    const StateCovariance correction = identity - kalman_gain * H;
    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * R * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    normalizeHullSide();
}

void PlanarHullEkf::processTrackEncoder(const TrackEncoderMeasurement& measurement)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }

    if (!std::isfinite(measurement.stamp) || !std::isfinite(measurement.track_velocity) ||
        !std::isfinite(measurement.variance))
    {
        throw std::invalid_argument("TrackEncoderMeasurement contains non-finite values");
    }

    if (measurement.variance <= 0.0) {
        throw std::invalid_argument("TrackEncoderMeasurement variance must be positive");
    }

    predict(measurement.stamp);

    const MotorModel::TrackJacobian H = motor_model_.trackJacobian(measurement.side);
    const double innovation = measurement.track_velocity - motor_model_.predictTrack(state_.mean, measurement.side);
    const double innovation_variance = (H * state_.covariance * H.transpose())(0, 0) + measurement.variance;

    if (!std::isfinite(innovation_variance) || innovation_variance <= 0.0) {
        throw std::runtime_error("Innovation variance is non-finite or non-positive");
    }

    const Eigen::Matrix<double, kStateSize, 1> kalman_gain = state_.covariance * H.transpose() / innovation_variance;
    state_.mean += kalman_gain * innovation;

    const StateCovariance identity = StateCovariance::Identity();
    const StateCovariance correction = identity - kalman_gain * H;
    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * measurement.variance * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    normalizeHullSide();
}

void PlanarHullEkf::processInclinometer(const InclinometerMeasurement& measurement)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }

    if (!std::isfinite(measurement.stamp) ||
        !std::isfinite(measurement.angle_x) ||
        !std::isfinite(measurement.angle_y) ||
        !std::isfinite(measurement.angle_z) ||
        !std::isfinite(measurement.direction_variance))
    {
        throw std::invalid_argument("InclinometerMeasurement contains non-finite values");
    }

    if (measurement.direction_variance <= 0.0){
        throw std::invalid_argument("InclinometerMeasurement variance must be positive");
    }

    predict(measurement.stamp);

    const InclinometerModel::MeasurementVector measured = InclinometerModel::measurementVector(measurement);
    // The inclinometer's filter (its accelerometer model).
    const double filter_tau = specific_force_model_.parameters().filter_tau;
    const InclinometerModel::MeasurementVector predicted =
        InclinometerModel::predictMeasurement(state_.mean, filter_tau);

    // 2D residual in the tangent plane of the predicted direction.
    const InclinometerModel::TangentBasis E = InclinometerModel::tangentBasis(predicted);
    const InclinometerModel::TangentVector innovation = E * (measured - predicted);
    const InclinometerModel::TangentJacobian H = E * InclinometerModel::jacobian(state_.mean, filter_tau);
    const InclinometerModel::TangentCovariance R = InclinometerModel::measurementCovariance(measurement);
    const InclinometerModel::TangentCovariance S = H * state_.covariance * H.transpose() + R;

    Eigen::LDLT<InclinometerModel::TangentCovariance> solver(S);
    if (solver.info() != Eigen::Success || !solver.isPositive()) {
        throw std::runtime_error("Innovation covariance is non-positive definite");
    }

    const Eigen::Matrix<double, 2, kStateSize> solved = solver.solve(H * state_.covariance);
    const Eigen::Matrix<double, kStateSize, 2> kalman_gain = solved.transpose();

    state_.mean += kalman_gain * innovation;
    state_.mean[kYawHull] = wrapAngle(state_.mean[kYawHull]);

    const StateCovariance identity = StateCovariance::Identity();
    const StateCovariance correction = identity - kalman_gain * H;

    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * R * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    normalizeHullSide();
}

void PlanarHullEkf::normalizeHullSide()
{
    state_.mean[kHullInclination] = wrapAngle(state_.mean[kHullInclination]);

    if (state_.mean[kHullInclination] >= 0.0) return;

    // T = diag(-1, -1, 1, 1, 1, 1, -1) plus a yaw offset of pi; P' = T * P * T.
    state_.mean[kXHull] = -state_.mean[kXHull];
    state_.mean[kYHull] = -state_.mean[kYHull];
    state_.mean[kYawHull] = wrapAngle(state_.mean[kYawHull] + kPi);
    state_.mean[kHullInclination] = -state_.mean[kHullInclination];

    for (const int index : {kXHull, kYHull, kHullInclination}) {
        state_.covariance.row(index) *= -1.0;
        state_.covariance.col(index) *= -1.0;
    }
}

bool PlanarHullEkf::processSpecificForce(const SpecificForceMeasurement& measurement)
{
    return applySpecificForce(measurement, specific_force_model_, specific_force_rejections_);
}

bool PlanarHullEkf::processImuSpecificForce(const ImuSpecificForceMeasurement& measurement)
{
    return applySpecificForce(measurement, imu_specific_force_model_, imu_specific_force_rejections_);
}

bool PlanarHullEkf::applySpecificForce(const SpecificForceMeasurement& measurement, const SpecificForceModel& model,
                                       int& rejections)
{
    if (!initialized_) {
        throw std::logic_error("PlanarHullEkf must be reset before processing measurements");
    }

    if (!std::isfinite(measurement.stamp) || !measurement.specific_force.allFinite() ||
        !std::isfinite(measurement.variance))
    {
        throw std::invalid_argument("SpecificForceMeasurement contains non-finite values");
    }

    if (measurement.variance <= 0.0) {
        throw std::invalid_argument("SpecificForceMeasurement variance must be positive");
    }

    predict(measurement.stamp);

    // Full 3D vector residual.
    const SpecificForceModel::MeasurementVector innovation =
        measurement.specific_force - model.predictMeasurement(state_.mean);
    const SpecificForceModel::MeasurementJacobian H = model.jacobian(state_.mean);
    const SpecificForceModel::MeasurementCovariance R = model.measurementCovariance(state_.mean, measurement);
    const SpecificForceModel::MeasurementCovariance S = H * state_.covariance * H.transpose() + R;

    Eigen::LDLT<SpecificForceModel::MeasurementCovariance> solver(S);
    if (solver.info() != Eigen::Success || !solver.isPositive()) {
        throw std::runtime_error("Innovation covariance is non-positive definite");
    }

    // Chi-square gate.
    const double nis = innovation.dot(solver.solve(innovation));
    if (specific_force_gate_ > 0.0 && nis > specific_force_gate_) {
        if (rejections < specific_force_gate_patience_) {
            ++rejections;
            return false;
        }
        // After `patience` rejections in a row: apply anyway.
    } else {
        rejections = 0;
    }

    const Eigen::Matrix<double, 3, kStateSize> solved = solver.solve(H * state_.covariance);
    const Eigen::Matrix<double, kStateSize, 3> kalman_gain = solved.transpose();

    state_.mean += kalman_gain * innovation;
    state_.mean[kYawHull] = wrapAngle(state_.mean[kYawHull]);

    const StateCovariance identity = StateCovariance::Identity();
    const StateCovariance correction = identity - kalman_gain * H;
    state_.covariance = correction * state_.covariance * correction.transpose() + kalman_gain * R * kalman_gain.transpose();
    state_.covariance = 0.5 * (state_.covariance + state_.covariance.transpose());

    normalizeHullSide();
    return true;
}

const PlanarHullState& PlanarHullEkf::state() const
{
    return state_;
}

} // namespace crawler_estimator