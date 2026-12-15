// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <deque>
#include <limits>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"
#include "crawler_estimator_core/slip_estimator.hpp"

namespace crawler_estimator
{

struct SlipDetectorConfig
{
    // Yaw channel: track yaw rate vs gyro, while the track speeds are steady.
    double steady_speed_change{0.02};   // [m/s]
    double gyro_window{0.05};           // [s]
    double yaw_rate_enter{0.1};         // [rad/s]
    double yaw_rate_exit{0.05};         // [rad/s]
    double yaw_enter_time{0.1};         // [s]
    double yaw_exit_time{0.2};          // [s]

    // Acceleration channel: encoder vs accelerometer speed change.
    double accel_window{0.5};           // [s]
    double accel_steady_range{0.08};    // [m/s]
    double accel_enter_sigma{4.0};
    double accel_exit_sigma{2.0};
    double accel_enter_time{0.1};       // [s]
    double accel_quiet_time{0.2};       // [s]
    double accel_max_time{2.0};         // [s]
    double accel_bias_std{0.2};         // [m/s^2]
    double standing_speed{0.02};        // [m/s]

    double unknown_slip_velocity_std{10.0};  // [m/s] of a track flagged by the yaw channel
};

// Parses the `slip_detector` yaml map.
SlipDetectorConfig parseSlipDetectorConfig(const YAML::Node& node);

// Threshold slip detector (gyro and accelerometer channels).
class SlipDetector : public SlipEstimator
{
public:
    SlipDetector(const SlipDetectorConfig& config, const MotorKinematics& kinematics,
                 const SpecificForceParameters& specific_force,
                 const SpecificForceParameters& imu_specific_force = SpecificForceParameters{});

    static constexpr double kDetected = 0.95;  // slip probability when flagged
    static constexpr double kClear = 0.05;     // when not

    void observe(const ManagedMeasurement& measurement, const PlanarHullState& state) override;
    SlipEstimate estimate(double stamp, const PlanarHullState& state) override;

    struct Sides
    {
        bool left{false};
        bool right{false};
    };
    struct Status
    {
        bool yaw_slip{false};
        bool accel_slip{false};
        Sides yaw_sides;
        double yaw_residual{std::numeric_limits<double>::quiet_NaN()};  // [rad/s], NaN if not judged
        double accel_sigma{std::numeric_limits<double>::quiet_NaN()};   // mismatch / std, NaN if not judged
    };
    const Status& status() const { return status_; }

private:
    struct Sample
    {
        double stamp;
        double value;
        double variance{0.0};
    };
    struct Side
    {
        bool valid{false};
        bool has_previous{false};
        double speed{0.0};           // [m/s] latest encoder value
        double previous_speed{0.0};
    };

    void judgeYaw(double stamp, const PlanarHullState& state);
    void judgeAcceleration(double stamp);
    // Accelerometer speed change in (from, to] and its variance.
    double accelerometerChange(double from, double to, double& variance) const;
    Sides attribute(double residual, const PlanarHullState& state) const;
    double encoderSpeed() const { return 0.5 * (left_.speed + right_.speed); }
    void addAcceleration(double stamp, const SpecificForceMeasurement& measurement, const SpecificForceModel& model,
                         double vibration_gain, const PlanarHullState& state);

    SlipDetectorConfig config_;
    double speed_per_rpm_;
    double track_separation_;
    SpecificForceModel specific_force_model_;
    SpecificForceParameters specific_force_;
    SpecificForceModel imu_specific_force_model_;
    SpecificForceParameters imu_specific_force_;

    Side left_, right_;
    std::deque<Sample> gyro_;
    std::deque<Sample> acceleration_;   // forward acceleration
    std::deque<Sample> encoder_speed_;  // mean track speed

    double yaw_above_since_{std::numeric_limits<double>::quiet_NaN()};
    double yaw_below_since_{std::numeric_limits<double>::quiet_NaN()};
    double accel_above_since_{std::numeric_limits<double>::quiet_NaN()};
    double accel_slip_speed_{0.0};      // encoder speed at the detection
    double accel_slip_since_{0.0};
    // Robot speed during an acceleration-channel slip.
    double slip_reference_speed_{0.0};
    double slip_speed_change_{0.0};
    double slip_speed_variance_{0.0};
    Status status_;
};

} // namespace crawler_estimator
