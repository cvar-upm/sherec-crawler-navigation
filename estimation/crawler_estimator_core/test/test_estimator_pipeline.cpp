// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/estimator_pipeline.hpp"
#include "crawler_estimator_core/sequential_ekf_estimator.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

ce::RawVector3Sample gyro(double stamp, std::uint64_t sequence)
{
  ce::RawVector3Sample sample;
  sample.stamp = stamp;
  sample.sequence = sequence;
  return sample;
}

// Facing up a wall: gravity direction along body x (identity mounting).
ce::RawInclination facingUp(double stamp, std::uint64_t sequence)
{
  ce::RawInclination sample;
  sample.stamp = stamp;
  sample.sequence = sequence;
  sample.angle_x = 0.5 * kPi;
  return sample;
}

}  // namespace

TEST(EstimatorPipeline, ParsesTheBlockConfiguration)
{
  const YAML::Node config = YAML::Load(R"(
gyro_input: gyro
track_separation: 0.4
process_noise: {forward_jerk_std: 2.0, yaw_acceleration_std: 0.2, gyro_bias_walk_std: 0.001, inclination_walk_std: 0.001}
specific_force: {gate: 16.0, sensor_position: [0.1, 0.0, 0.0]}
initial_position_std: 0.05
measurement_manager: {left_motor_sign: -1}
)");
  const ce::EstimatorSetup setup = ce::parseEstimatorSetup(config);

  EXPECT_DOUBLE_EQ(setup.kinematics.track_separation, 0.4);
  EXPECT_DOUBLE_EQ(setup.specific_force.half_track_separation, 0.2);
  EXPECT_DOUBLE_EQ(setup.process_noise.forward_jerk_std, 2.0);
  EXPECT_DOUBLE_EQ(setup.specific_force_gate, 16.0);
  EXPECT_DOUBLE_EQ(setup.specific_force.sensor_position.x(), 0.1);
  EXPECT_DOUBLE_EQ(setup.initial_position_std, 0.05);
  EXPECT_DOUBLE_EQ(setup.measurement.left_motor_sign, -1.0);
}

TEST(EstimatorPipeline, ParsesTheSlipHandling)
{
  const ce::EstimatorSetup setup = ce::parseEstimatorSetup(YAML::Load("slip_handling: {mode: all}"));
  EXPECT_EQ(setup.slip_handling.mode, ce::SlipHandling::Mode::kAll);
  EXPECT_EQ(ce::parseEstimatorSetup(YAML::Load("{}")).slip_handling.mode, ce::SlipHandling::Mode::kSide);
  EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("slip_handling: {mode: left}")), std::runtime_error);
}

TEST(EstimatorPipeline, RejectsKeysThatMovedToTheManager)
{
  EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("measurement_noise: {gyro_std: 0.1}")), std::runtime_error);
  EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("left_motor_sign: -1")), std::runtime_error);
}

TEST(EstimatorPipeline, StartsAtTheFirstAttitudeSample)
{
  ce::EstimatorPipeline pipeline;

  pipeline.measurements().addGyroscope(gyro(0.10, 1));
  EXPECT_FALSE(pipeline.update());
  EXPECT_FALSE(pipeline.initialized());

  pipeline.measurements().addInclination(facingUp(0.20, 2));
  EXPECT_TRUE(pipeline.update());
  ASSERT_TRUE(pipeline.initialized());
  EXPECT_DOUBLE_EQ(pipeline.state().stamp, 0.20);
  ASSERT_TRUE(pipeline.initialYaw().has_value());
  EXPECT_NEAR(*pipeline.initialYaw(), 0.5 * kPi, 1e-6);  // facing up the wall

  // Older than the state: skipped, not applied.
  pipeline.measurements().addGyroscope(gyro(0.15, 3));
  pipeline.update();
  EXPECT_EQ(pipeline.skipped(), 1u);
  EXPECT_DOUBLE_EQ(pipeline.state().stamp, 0.20);

  pipeline.measurements().addGyroscope(gyro(0.30, 4));
  EXPECT_TRUE(pipeline.update());
  EXPECT_DOUBLE_EQ(pipeline.state().stamp, 0.30);
}

namespace
{

// Returns a fixed slip estimate and records what it was asked.
struct FixedSlip : ce::SlipEstimator
{
  explicit FixedSlip(const ce::SlipEstimate& estimate) : result(estimate) {}
  void observe(const ce::ManagedMeasurement&, const ce::PlanarHullState&) override { ++observed; }
  ce::SlipEstimate estimate(double stamp, const ce::PlanarHullState&) override
  {
    ++calls;
    ce::SlipEstimate e = result;
    e.stamp = stamp;
    return e;
  }
  ce::SlipEstimate result;
  int calls{0};
  int observed{0};
};

// The left track slips with an unknown slip velocity.
ce::SlipEstimate leftUnknown()
{
  ce::SlipEstimate e;
  e.left_probability = 0.95;
  e.right_probability = 0.05;
  e.left_velocity_variance = 100.0;
  return e;
}

// Both motors at `rpm`, both TPDOs fresh.
ce::RawMotorStatus driving(double stamp, std::uint64_t sequence, double rpm)
{
  ce::RawMotorStatus status;
  status.stamp = stamp;
  status.sequence = sequence;
  status.left = {true, true, rpm, true, false, 0.0, std::nullopt};
  status.right = {true, true, rpm, true, false, 0.0, std::nullopt};
  return status;
}

// Speed and yaw rate after the start and one encoder update with both tracks at 3000 rpm.
std::pair<double, double> afterOneEncoderUpdate(ce::EstimatorPipeline& pipeline)
{
  pipeline.measurements().addInclination(facingUp(0.0, 1));
  pipeline.update();
  pipeline.measurements().addMotorStatus(driving(0.01, 2, 3000.0));
  pipeline.update();
  return {pipeline.state().mean[ce::kForwardVelocity], pipeline.state().mean[ce::kYawRate]};
}

}  // namespace

TEST(EstimatorPipeline, SlippingTrackIsNotTrusted)
{
  ce::EstimatorPipeline nominal;
  const auto [v_nominal, r_nominal] = afterOneEncoderUpdate(nominal);
  EXPECT_GT(v_nominal, 0.1);
  EXPECT_NEAR(r_nominal, 0.0, 1e-9);  // equal track speeds: no turn
  EXPECT_EQ(nominal.slipEstimate().source, ce::SlipSource::kNone);

  // Side: only the right track counts.
  ce::EstimatorPipeline side;
  auto estimator = std::make_shared<FixedSlip>(leftUnknown());
  side.setSlipEstimator(estimator);
  const auto [v_side, r_side] = afterOneEncoderUpdate(side);
  EXPECT_EQ(estimator->calls, 1);
  EXPECT_GE(estimator->observed, 1);
  EXPECT_TRUE(side.slipEstimate().leftSlipping());
  EXPECT_FALSE(side.slipEstimate().rightSlipping());
  EXPECT_DOUBLE_EQ(side.slipEstimate().stamp, 0.01);
  EXPECT_EQ(side.slipLeft(), 1u);
  EXPECT_LT(v_side, v_nominal);
  EXPECT_GT(v_side, 0.0);
  EXPECT_GT(r_side, 0.0);

  // All: no encoder update at all.
  ce::EstimatorSetup setup;
  setup.slip_handling.mode = ce::SlipHandling::Mode::kAll;
  ce::EstimatorPipeline all(setup);
  all.setSlipEstimator(std::make_shared<FixedSlip>(leftUnknown()));
  const auto [v_all, r_all] = afterOneEncoderUpdate(all);
  EXPECT_EQ(all.droppedForSlip(), 1u);
  EXPECT_DOUBLE_EQ(v_all, 0.0);
  EXPECT_DOUBLE_EQ(r_all, 0.0);
}

TEST(EstimatorPipeline, KnownSlipVelocityGivesTheGroundSpeed)
{
  // Tracks spin, slip velocity = track speed: the robot stands.
  const double speed_per_rpm = 2.0 * kPi / 60.0 * 0.04 / 50.0;
  ce::SlipEstimate spin;
  spin.left_probability = spin.right_probability = 1.0;
  spin.left_velocity_mean = spin.right_velocity_mean = 3000.0 * speed_per_rpm;
  spin.left_velocity_variance = spin.right_velocity_variance = 1e-6;
  ce::EstimatorPipeline pipeline;
  pipeline.setSlipEstimator(std::make_shared<FixedSlip>(spin));
  const auto [v, r] = afterOneEncoderUpdate(pipeline);
  EXPECT_NEAR(v, 0.0, 1e-3);
  EXPECT_NEAR(r, 0.0, 1e-9);
}

TEST(EstimatorPipeline, RejectsTheRemovedSlippingRpmStd)
{
  EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("slip_handling: {slipping_rpm_std: 1000}")), std::runtime_error);
}

TEST(EstimatorPipeline, ImuAccelerometerBiasIsCalibratedWhileStanding)
{
  // Facing up a wall, identity mountings: gravity reads +g along body x on both sensors.
  const ce::EstimatorSetup setup = ce::parseEstimatorSetup(YAML::Load(R"(
measurement_manager: {inclinometer_source: specific_force, imu_accelerometer: true}
imu_specific_force: {gravity: 9.81, sensor_position: [0.0, 0.0, 0.0], bias_time_constant: 1.0}
)"));
  ce::EstimatorPipeline pipeline(setup);
  const Eigen::Vector3d bias(0.05, -0.03, 0.02);

  std::uint64_t sequence = 0;
  for (int i = 0; i < 50; ++i) {
    const double t = 0.02 * i;
    ce::RawVector3Sample inclinometer = gyro(t, ++sequence);
    inclinometer.vector = Eigen::Vector3d(setup.specific_force.gravity, 0.0, 0.0);
    pipeline.measurements().addInclinometerAcceleration(inclinometer);
    ce::RawVector3Sample imu = gyro(t + 0.001, ++sequence);
    imu.vector = Eigen::Vector3d(9.81, 0.0, 0.0) + bias;
    pipeline.measurements().addImuAcceleration(imu);
    pipeline.update();
  }
  ASSERT_TRUE(pipeline.initialized());
  EXPECT_TRUE(pipeline.imuAccelerometerBias().isApprox(bias, 1e-2)) << pipeline.imuAccelerometerBias().transpose();
  // With the bias removed the IMU agrees with the inclinometer: no forward acceleration.
  EXPECT_NEAR(pipeline.state().mean[ce::kForwardAcceleration], 0.0, 1e-3);
}

TEST(EstimatorPipeline, ImuBiasAtStandstillIsAgainstGravityOnly)
{
  // The inclinometer pulls the state's forward acceleration away from 0 (an inconsistent sensor); standing, the
  // IMU bias is still its offset from gravity, not from the state's acceleration (which it would then confirm).
  const ce::EstimatorSetup setup = ce::parseEstimatorSetup(YAML::Load(R"(
measurement_manager: {inclinometer_source: specific_force, imu_accelerometer: true}
imu_specific_force: {gravity: 9.81, sensor_position: [0.0, 0.0, 0.0], bias_time_constant: 1.0}
)"));
  ce::EstimatorPipeline pipeline(setup);
  const Eigen::Vector3d bias(0.05, -0.03, 0.02);
  std::uint64_t sequence = 0;
  for (int i = 0; i < 100; ++i) {
    const double t = 0.02 * i;
    ce::RawVector3Sample inclinometer = gyro(t, ++sequence);
    inclinometer.vector = Eigen::Vector3d(setup.specific_force.gravity + 0.5, 0.0, 0.0);
    pipeline.measurements().addInclinometerAcceleration(inclinometer);
    ce::RawVector3Sample imu = gyro(t + 0.001, ++sequence);
    imu.vector = Eigen::Vector3d(9.81, 0.0, 0.0) + bias;
    pipeline.measurements().addImuAcceleration(imu);
    pipeline.update();
  }
  ASSERT_TRUE(pipeline.initialized());
  EXPECT_GT(std::abs(pipeline.state().mean[ce::kForwardAcceleration]), 0.02);
  EXPECT_TRUE(pipeline.imuAccelerometerBias().isApprox(bias, 1e-2)) << pipeline.imuAccelerometerBias().transpose();
}

ce::ManagedMeasurement managed(ce::MeasurementPayload payload, double stamp)
{
    ce::ManagedMeasurement measurement;
    measurement.time.gateway_stamp = measurement.time.effective_stamp = stamp;
    measurement.payload = std::move(payload);
    return measurement;
}

TEST(SequentialEkfEstimator, AppliesNothingOlderThanTheState)
{
    ce::SequentialEkfEstimator backend{ce::PlanarHullEkf{}};
    backend.reset(1.0, ce::StateVector::Zero(), 1e-2 * ce::StateCovariance::Identity());

    EXPECT_EQ(backend.process(managed(ce::GyroscopeMeasurement{1.5, 0.1, 1e-4}, 1.5)), ce::MeasurementResult::kApplied);
    EXPECT_DOUBLE_EQ(backend.state().stamp, 1.5);
    EXPECT_EQ(backend.process(managed(ce::GyroscopeMeasurement{1.2, 0.1, 1e-4}, 1.2)), ce::MeasurementResult::kTooOld);
    EXPECT_DOUBLE_EQ(backend.state().stamp, 1.5);
}

TEST(SequentialEkfEstimator, ReportsGatedSpecificForce)
{
    // Gate on, the measurement far off: rejected.
    ce::SequentialEkfEstimator backend{ce::PlanarHullEkf{ce::ProcessNoise{}, ce::MotorKinematics{},
                                                         ce::SpecificForceParameters{}, 16.27, 10}};
    ce::StateVector mean = ce::StateVector::Zero();
    mean[ce::kYawHull] = 0.5 * kPi;
    mean[ce::kHullInclination] = 0.5 * kPi;
    backend.reset(0.0, mean, 1e-6 * ce::StateCovariance::Identity());
    ce::SpecificForceMeasurement far;
    far.stamp = 0.05;
    far.specific_force = Eigen::Vector3d(0.0, 9.778, 0.0);
    EXPECT_EQ(backend.process(managed(far, 0.05)), ce::MeasurementResult::kGated);
}

// Sampling time = gateway stamp - 2 ms, sample id = sequence.
class ShiftedTiming : public ce::TimingOracle
{
public:
    void annotate(ce::ManagedMeasurement& measurement) const override
    {
        ++calls;
        measurement.time.sample = ce::OracleSample{measurement.time.gateway_stamp - 0.002, measurement.sequence};
    }
    mutable int calls{0};
};

TEST(EstimatorPipeline, TimingOracleDoesNotChangeTheSequentialEkf)
{
    const ce::EstimatorSetup setup;
    ce::EstimatorPipeline plain(setup);
    ce::EstimatorPipeline annotated(setup);
    const auto oracle = std::make_shared<ShiftedTiming>();
    annotated.setTimingOracle(oracle);

    std::uint64_t sequence = 0;
    for (int i = 0; i < 20; ++i) {
        const double t = 0.01 * i;
        for (auto* pipeline : {&plain, &annotated}) {
            pipeline->measurements().addInclination(facingUp(t, sequence + 1));
            ce::RawVector3Sample rate = gyro(t + 0.005, sequence + 2);
            rate.vector.z() = 0.1;
            pipeline->measurements().addGyroscope(rate);
            pipeline->update();
        }
        sequence += 2;
    }
    EXPECT_GT(oracle->calls, 0);
    EXPECT_EQ(annotated.state().mean, plain.state().mean);
    EXPECT_EQ(annotated.state().covariance, plain.state().covariance);
}

TEST(EstimatorPipeline, ParsesTheBackend)
{
    EXPECT_EQ(ce::parseEstimatorSetup(YAML::Load("estimator_backend: sequential_ekf")).backend,
              ce::EstimatorSetup::BackendKind::kSequentialEkf);
    const ce::EstimatorSetup lag = ce::parseEstimatorSetup(
        YAML::Load("{estimator_backend: fixed_lag, fixed_lag: {clone_period: 0.01, clones: 20}}"));
    EXPECT_EQ(lag.backend, ce::EstimatorSetup::BackendKind::kFixedLag);
    EXPECT_DOUBLE_EQ(lag.fixed_lag.clone_period, 0.01);
    EXPECT_EQ(lag.fixed_lag.clones, 20);
    EXPECT_EQ(lag.delay_model.type, ce::DelayModelSetup::Type::kNone);
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("estimator_backend: known_delay_fixed_lag")), std::runtime_error);
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("fixed_lag: {clones: 0}")), std::runtime_error);
}

TEST(EstimatorPipeline, ParsesTheSensorFilters)
{
    const ce::EstimatorSetup setup = ce::parseEstimatorSetup(
        YAML::Load("{encoder_velocity_window: 0.01, specific_force: {filter_tau: 0.02}}"));
    EXPECT_DOUBLE_EQ(setup.kinematics.encoder_velocity_window, 0.01);
    EXPECT_DOUBLE_EQ(setup.specific_force.filter_tau, 0.02);
    // The IMU is another sensor.
    EXPECT_DOUBLE_EQ(setup.imu_specific_force.filter_tau, 0.0);
    EXPECT_DOUBLE_EQ(ce::parseEstimatorSetup(YAML::Load("{imu_specific_force: {filter_tau: 0.003}}"))
                         .imu_specific_force.filter_tau, 0.003);
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("encoder_velocity_window: -0.01")), std::runtime_error);
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load("specific_force: {filter_tau: -1.0}")), std::runtime_error);
}
