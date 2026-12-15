// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/context_estimator.hpp"
#include "crawler_estimator_core/delay_distribution_provider.hpp"
#include "crawler_estimator_core/estimator_backend.hpp"
#include "crawler_estimator_core/fixed_lag_estimator.hpp"
#include "crawler_estimator_core/hull_geometry.hpp"
#include "crawler_estimator_core/math.hpp"
#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/motor_model.hpp"
#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/slip_detector.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"
#include "crawler_estimator_core/slip_estimate.hpp"
#include "crawler_estimator_core/slip_estimator.hpp"
#include "crawler_estimator_core/slip_filter.hpp"
#include "crawler_estimator_core/time_offset_estimator.hpp"
#include "crawler_estimator_core/timing_oracle.hpp"

namespace crawler_estimator
{

// Use of the slip estimate.
struct SlipHandling
{
    enum class Mode
    {
        kSide,  // correct each track by its slip velocity
        kAll,   // drop the encoder update while any track slips
    };
    Mode mode{Mode::kSide};
};

// Estimator configuration.
struct EstimatorSetup
{
    MeasurementManagerConfig measurement;
    MotorKinematics kinematics;
    ProcessNoise process_noise;
    TurnSlide turn_slide;
    ContextConfig context;
    SpecificForceParameters specific_force;
    SpecificForceParameters imu_specific_force;
    // [s] IMU accelerometer bias averaging at standstill, 0 = off
    double imu_bias_time_constant{2.0};
    // [rad/s] zero angular rate update after each gyro sample at standstill (standing tracks without slip, quiet
    // IMU), 0 = off
    double zero_yaw_rate_std{0.0};
    double specific_force_gate{0.0};       // chi-square NIS gate, 0 = off
    int specific_force_gate_patience{10};
    double initial_inclination{0.5 * kPi};  // [rad]
    double initial_position_std{0.0};      // [m]
    HullReference hull_reference;
    SlipHandling slip_handling;
    enum class BackendKind { kSequentialEkf, kFixedLag };
    BackendKind backend{BackendKind::kSequentialEkf};
    FixedLagConfig fixed_lag;
    DelayModelSetup delay_model;  // delay PDFs for the fixed lag
    TimeOffsetEstimatorConfig time_offset_estimation;  // shifts the delay PDFs of the inclinometer and motors

    // Slip estimator.
    enum class SlipEstimatorKind { kNone, kDetector, kFilter };
    SlipEstimatorKind slip_estimator{SlipEstimatorKind::kNone};
    SlipDetectorConfig slip_detector;
    SlipFilterConfig slip_filter;
};

// Parses the StateEstimatorBlock config; relative file names are found in `base_directory`.
EstimatorSetup parseEstimatorSetup(const YAML::Node& config, const std::string& base_directory = "");

// Raw samples -> measurement manager -> slip estimator -> EKF. Used by the BPE block and the replay.
class EstimatorPipeline
{
public:
    explicit EstimatorPipeline(const EstimatorSetup& setup = {});

    MeasurementManager& measurements() { return manager_; }
    const MeasurementManager& measurements() const { return manager_; }

    // Processes the ready measurements; true if the state was updated.
    bool update();

    bool initialized() const { return initialized_; }
    // Initial yaw from gravity; empty if not started or not observable.
    std::optional<double> initialYaw() const { return initial_yaw_; }
    const PlanarHullState& state() const { return backend_->state(); }
    const EstimatorBackend& backend() const { return *backend_; }
    // The delay model, if any.
    const DelayDistributionProvider* delayProvider() const { return delay_provider_.get(); }
    // Time offsets of the inclinometer, left and right motor relative to the IMU [s], and their std:
    // estimated outside the filter, else by the backend; empty if none.
    Eigen::VectorXd timeOffsets() const;
    Eigen::VectorXd timeOffsetStd() const;
    const EstimatorSetup& setup() const { return setup_; }

    // Replaces the slip estimator of the setup (e.g. by an oracle, or none).
    void setSlipEstimator(std::shared_ptr<SlipEstimator> estimator)
    {
        slip_estimator_ = std::move(estimator);
        detector_.reset();
        filter_estimator_.reset();
    }
    // Replaces the delay model of the setup (or none).
    void setDelayProvider(std::shared_ptr<DelayDistributionProvider> provider) { delay_provider_ = std::move(provider); }
    // Sampling times for the measurements (offline oracle only).
    void setTimingOracle(std::shared_ptr<const TimingOracle> oracle) { timing_oracle_ = std::move(oracle); }
    // Sees every measurement after the delay model and the oracle (offline reports).
    void setMeasurementObserver(std::function<void(const ManagedMeasurement&)> observer)
    {
        measurement_observer_ = std::move(observer);
    }
    // The setup's slip estimator, if it is in use.
    const SlipDetector* slipDetector() const { return detector_.get(); }
    const SlipFilter* slipFilter() const { return filter_estimator_.get(); }
    // Slip estimate of the latest encoder update.
    const SlipEstimate& slipEstimate() const { return slip_estimate_; }
    // Contact context from turning, and the turn slide in use.
    const ContextEstimator& context() const { return context_; }
    const TurnSlide& turnSlide() const { return turn_slide_; }
    // Latest encoder update before the slip correction.
    const MotorEncoderMeasurement& lastEncoderMeasurement() const { return last_encoder_; }

    // Measurements not applied.
    std::uint64_t skipped() const { return skipped_; }
    std::uint64_t gatedSpecificForce() const { return gated_specific_force_; }
    std::uint64_t gatedImuSpecificForce() const { return gated_imu_specific_force_; }
    std::uint64_t tooOld() const { return too_old_; }
    std::uint64_t repeated() const { return repeated_; }
    // IMU accelerometer bias, body frame [m/s^2].
    const Eigen::Vector3d& imuAccelerometerBias() const { return imu_bias_; }
    // Encoder updates with a slipping track, and dropped ones.
    std::uint64_t slipLeft() const { return slip_left_; }
    std::uint64_t slipRight() const { return slip_right_; }
    std::uint64_t droppedForSlip() const { return dropped_for_slip_; }

private:
    void initializeFrom(double stamp, const std::optional<double>& yaw);
    void process(const ManagedMeasurement& measurement);
    void processMotorEncoder(ManagedMeasurement& measurement);
    void count(const ManagedMeasurement& measurement, MeasurementResult result);
    void correctImuBias(ImuSpecificForceMeasurement& measurement);
    // Time offset estimation: its sensor inputs, and the shift of the delay PDFs.
    void observeTiming(const ManagedMeasurement& measurement);
    void observeTrackTiming(const ManagedMeasurement& measurement);
    // Turning samples into the contact context; its turn slide into the backend.
    void observeContext(const ManagedMeasurement& measurement);
    void shiftByTimeOffsets(ManagedMeasurement& measurement) const;

    EstimatorSetup setup_;
    MeasurementManager manager_;
    std::unique_ptr<EstimatorBackend> backend_;
    SpecificForceModel imu_model_;
    Eigen::Vector3d imu_bias_{Eigen::Vector3d::Zero()};
    std::uint64_t imu_bias_samples_{0};
    double last_imu_bias_stamp_{0.0};
    std::deque<Eigen::Vector3d> recent_imu_;  // latest IMU specific forces, for the quiet test of the bias
    bool standing_{true};
    ContextEstimator context_;
    bool imu_quiet_{false};
    TurnSlide turn_slide_;
    bool initialized_{false};
    std::optional<double> initial_yaw_;
    std::uint64_t skipped_{0};
    std::uint64_t gated_specific_force_{0};
    std::uint64_t gated_imu_specific_force_{0};
    std::uint64_t too_old_{0};
    std::uint64_t repeated_{0};
    std::shared_ptr<DelayDistributionProvider> delay_provider_;
    std::unique_ptr<TimeOffsetEstimator> offset_estimator_;
    std::shared_ptr<const TimingOracle> timing_oracle_;
    std::function<void(const ManagedMeasurement&)> measurement_observer_;
    std::shared_ptr<SlipEstimator> slip_estimator_;
    std::shared_ptr<SlipDetector> detector_;
    std::shared_ptr<SlipFilter> filter_estimator_;
    SlipEstimate slip_estimate_;
    MotorEncoderMeasurement last_encoder_;
    std::uint64_t slip_left_{0};
    std::uint64_t slip_right_{0};
    std::uint64_t dropped_for_slip_{0};
};

} // namespace crawler_estimator
