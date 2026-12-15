// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <limits>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/slip_estimator.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"
#include "crawler_estimator_core/timed_sensor_history.hpp"

namespace crawler_estimator
{

struct SlipFilterConfig
{
    // Gripping track.
    double grip_std{0.01};                    // [m/s]
    double grip_time_constant{0.02};          // [s]
    // Slipping track.
    double slip_rate_std{1.0};                // [m/s/sqrt(s)]
    double slip_time_constant{5.0};           // [s]
    // Grip <-> slip switching per track.
    double slip_onset_rate{0.2};              // [1/s]
    double slip_end_rate{1.0};                // [1/s]
    // Uphill-moving track slips more easily.
    double uphill_factor{10.0};
    double uphill_speed{0.01};                // [m/s]
    double common_slip_onset_rate{0.1};       // [1/s] both tracks at once
    // Both tracks slipping: their common slip is seen only in accelerometer speed changes (aliased in impacts).
    double common_slip_std{0.0};              // [m/s] added to the output, weighted by the mode probability

    double gyro_window{0.05};                 // [s]
    double stale_time{0.15};                  // [s] the other side may lag this long after a change
    double accel_relative_error{0.2};
    double encoder_std{0.0};                  // [m/s] one track's speed noise; 0: from the encoder updates
    // Standstill anchor: both slips ~0.
    double standing_speed{0.02};              // [m/s]
    double quiet_time{0.3};                   // [s]
    double standstill_slip_std{0.05};         // [m/s]
    // Slow tracks, accelerometer not quiet: grip is unconfirmed (stop impact or slide), the common slip is left
    // to the estimator's accelerometer.
    double standing_slide_std{0.0};           // [m/s] added to the output
    double slide_speed{0.05};                 // [m/s] tracks below it do not confirm grip

    // Sampling times of the inputs: gateway stamps; the delay model's (gateway stamp - PDF mean, its online sample
    // ids); or the true ones of the timing oracle (offline only).
    enum class TimeSource { kGateway, kModel, kOracle };
    TimeSource time_source{TimeSource::kGateway};
    double history_span{1.0};                 // [s] kept gyro, accelerometer and state history
};

// Parses the `slip_filter` yaml map.
SlipFilterConfig parseSlipFilterConfig(const YAML::Node& node);

// Slip filter: IMM over grip / slip of each track, from the gyro and the encoder vs accelerometer speed change.
// Inputs are kept by sampling time: an estimate at an encoder sample uses the gyro and accelerometer up to it.
class SlipFilter : public SlipEstimator
{
public:
    SlipFilter(const SlipFilterConfig& config, const MotorKinematics& kinematics,
               const SpecificForceParameters& specific_force,
               const SpecificForceParameters& imu_specific_force = SpecificForceParameters{});

    void observe(const ManagedMeasurement& measurement, const PlanarHullState& state) override;
    SlipEstimate estimate(double stamp, const PlanarHullState& state) override;

    // Mode order: both grip, left slips, right slips, both slip.
    static constexpr std::size_t kModes = 4;
    static constexpr bool slips(std::size_t mode, std::size_t side) { return (mode >> side) & 1u; }

    struct Status
    {
        std::array<double, kModes> mode_probability{};
        double differential_measurement{std::numeric_limits<double>::quiet_NaN()};  // [m/s]
        double common_change_measurement{std::numeric_limits<double>::quiet_NaN()}; // [m/s]
        std::uint64_t late_samples{0};    // by sampling time: accelerometer samples in an integrated interval, not used
        std::uint64_t missing_oracle{0};  // model or oracle time source, inputs without a sampling time: gateway stamp
    };
    const Status& status() const { return status_; }

private:
    struct Mode
    {
        Eigen::Vector2d mean{Eigen::Vector2d::Zero()};      // (s_L, s_R)
        Eigen::Matrix2d covariance{Eigen::Matrix2d::Zero()};
    };

    // Sampling time of an input.
    double sampleTime(const ManagedMeasurement& measurement, const std::optional<OracleSample>& sample);
    // The sample of a single-sensor input or of one track (side), by the time source; empty with gateway stamps.
    std::optional<OracleSample> sample(const ManagedMeasurement& measurement, int side = -1) const;
    void mix(double dt, const PlanarHullState& state);
    // Decays one mode over dt; returns the process noise.
    void propagate(std::size_t mode, double dt, Eigen::Matrix2d& noise);
    void addAcceleration(double stamp, const SpecificForceMeasurement& measurement, const SpecificForceModel& model,
                         double vibration_gain, const PlanarHullState& state);
    // Oracle time source: accelerometer speed change since the previous estimate, up to `to`.
    void integrateAcceleration(double to);

    SlipFilterConfig config_;
    double speed_per_rpm_;
    double track_separation_;
    SpecificForceModel specific_force_model_;
    SpecificForceModel imu_specific_force_model_;
    double vibration_gain_;
    double imu_vibration_gain_;

    // Latest encoder speeds [m/s] and their noise.
    double left_{0.0}, right_{0.0};
    double encoder_variance_{0.0};           // [(m/s)^2] one side
    double encoder_mean_variance_{0.0};      // [(m/s)^2] mean of both sides
    double left_change_{0.0}, right_change_{0.0};
    double left_change_stamp_{-1.0e9}, right_change_stamp_{-1.0e9};
    double previous_encoder_speed_{0.0};
    // Oracle time source: latest sampling time of the tracks in an encoder message, and their sample ids.
    double encoder_stamp_{std::numeric_limits<double>::quiet_NaN()};
    std::array<std::optional<std::uint64_t>, 2> track_ids_;

    TimedSensorHistory gyro_;          // [rad/s]
    TimedSensorHistory acceleration_;  // by sampling time: forward [m/s^2]
    StateHistory states_;
    double integrated_until_{-std::numeric_limits<double>::infinity()};

    // Accelerometer speed change since the previous estimate.
    double accelerometer_change_{0.0};
    double accelerometer_variance_{0.0};
    struct Change
    {
        double stamp;
        double change;
        double variance;
    };
    std::deque<Change> recent_changes_;
    double last_acceleration_stamp_{std::numeric_limits<double>::quiet_NaN()};  // gateway time source
    bool has_acceleration_{false};

    bool started_{false};
    double stamp_{0.0};
    std::array<Mode, kModes> modes_;
    std::array<double, kModes> probability_{};
    Status status_;
};

} // namespace crawler_estimator
