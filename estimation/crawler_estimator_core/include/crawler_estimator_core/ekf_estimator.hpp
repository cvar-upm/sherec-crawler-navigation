// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/estimator.hpp"
#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"

namespace crawler_estimator
{

class PlanarHullEkf final : public Estimator
{
public:
    explicit PlanarHullEkf(const ProcessNoise& process_noise = ProcessNoise{},
                           const MotorKinematics& motor_kinematics = MotorKinematics{},
                           const SpecificForceParameters& specific_force = SpecificForceParameters{},
                           double specific_force_gate = 0.0, int specific_force_gate_patience = 10,
                           const SpecificForceParameters& imu_specific_force = SpecificForceParameters{},
                           const TurnSlide& turn_slide = TurnSlide{});

    void reset(double stamp, const StateVector& initial_mean, const StateCovariance& initial_covariance) override;
    void predict(double stamp) override;

    void processGyroscope(const GyroscopeMeasurement& measurement) override;
    void processMotorEncoder(const MotorEncoderMeasurement& measurement) override;
    void processInclinometer(const InclinometerMeasurement& measurement) override;
    void processTrackEncoder(const TrackEncoderMeasurement& measurement);
    // Yaw rate = 0 at the current stamp (standstill).
    void processZeroYawRate(double variance);
    void setTurnSlide(const TurnSlide& slide) { turn_slide_ = slide; }
    const MotorModel& motorModel() const { return motor_model_; }

    // False if the chi-square gate rejected it.
    bool processSpecificForce(const SpecificForceMeasurement& measurement);
    // The same for the IMU accelerometer.
    bool processImuSpecificForce(const ImuSpecificForceMeasurement& measurement);

    const PlanarHullState& state() const override;

private:
    // Keeps the inclination in [0, pi].
    void normalizeHullSide();
    bool applySpecificForce(const SpecificForceMeasurement& measurement, const SpecificForceModel& model,
                            int& rejections);

    ProcessNoise process_noise_;
    TurnSlide turn_slide_;
    MotorModel motor_model_;
    SpecificForceModel specific_force_model_;
    double specific_force_gate_{0.0};
    int specific_force_gate_patience_{10};
    int specific_force_rejections_{0};  // in a row
    SpecificForceModel imu_specific_force_model_;
    int imu_specific_force_rejections_{0};
    PlanarHullState state_;
    bool initialized_{false};
};

} // namespace crawler_estimator