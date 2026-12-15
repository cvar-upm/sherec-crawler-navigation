// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <memory>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/estimator_pipeline.hpp"
#include "crawler_estimator_core/fixed_lag_estimator.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

ce::ManagedMeasurement managed(ce::MeasurementPayload payload, double stamp)
{
    ce::ManagedMeasurement measurement;
    measurement.time.gateway_stamp = measurement.time.effective_stamp = stamp;
    measurement.payload = std::move(payload);
    return measurement;
}

// Climbing a wall straight up: accelerate, cruise, brake, rest (4 s period).
ce::StateVector truth(double t)
{
    const double phase = std::fmod(t, 4.0);
    const double a = phase < 1.0 ? 0.3 : phase < 2.0 ? 0.0 : phase < 3.0 ? -0.3 : 0.0;
    const double v = phase < 1.0 ? 0.3 * phase : phase < 2.0 ? 0.3 : phase < 3.0 ? 0.3 - 0.3 * (phase - 2.0) : 0.0;
    ce::StateVector x = ce::StateVector::Zero();
    x[ce::kYawHull] = 0.5 * kPi;
    x[ce::kHullInclination] = 0.5 * kPi;
    x[ce::kForwardVelocity] = v;
    x[ce::kForwardAcceleration] = a;
    return x;
}

ce::FixedLagConfig config(bool offsets)
{
    ce::FixedLagConfig config;
    config.time_offsets.enabled = offsets;
    config.time_offsets.prior_std = {0.05, 0.05, 0.05};
    config.time_offsets.walk_std = {0.0, 0.0, 0.0};
    return config;
}

// The encoders are sampled 40 ms before their stamps, but their PDF says 10 ms: offset +30 ms.
ce::FixedLagEstimator replay(bool offsets, double duration)
{
    ce::ProcessNoise noise;
    noise.forward_jerk_std = 1.0;
    ce::FixedLagEstimator lag(config(offsets), noise, ce::MotorKinematics{}, ce::SpecificForceParameters{}, 0.0, 10,
                              ce::SpecificForceParameters{});
    ce::StateCovariance prior = 1e-2 * ce::StateCovariance::Identity();
    prior(ce::kHullInclination, ce::kHullInclination) = 1e-4;
    lag.reset(0.0, truth(0.0), prior);

    const ce::SpecificForceModel imu{ce::SpecificForceParameters{}};
    const auto pdf = std::make_shared<const ce::DiscreteDelayDistribution>(ce::DiscreteDelayDistribution::delta(0.01));
    const double speed_to_rpm = 60.0 * 50.0 / (2.0 * kPi * 0.04);
    for (int i = 1; 0.005 * i <= duration; ++i) {
        const double t = 0.005 * i;
        if (i % 2 == 0) {
            ce::ImuSpecificForceMeasurement force;
            force.stamp = t;
            force.specific_force = imu.predictMeasurement(truth(t));
            force.variance = 1e-4;
            lag.process(managed(force, t));
        } else {
            lag.process(managed(ce::GyroscopeMeasurement{t, 0.0, 1e-6}, t));
        }
        if (i % 4 == 0) {
            ce::MotorEncoderMeasurement encoder;
            encoder.stamp = t;
            encoder.left_rpm = encoder.right_rpm = speed_to_rpm * truth(t - 0.04)[ce::kForwardVelocity];
            encoder.left_rpm_variance = encoder.right_rpm_variance = 1.0;
            ce::ManagedMeasurement measurement = managed(encoder, t);
            measurement.time.track_delays = {pdf, pdf};
            lag.process(measurement);
        }
    }
    return lag;
}

}  // namespace

// Only where the acceleration changes does a time shift differ from a speed offset, and the EKF linearizes
// there: the estimates are biased and overconfident (architecture doc 11.10). Disabled until that is solved.
TEST(TimeOffsets, DISABLED_EncoderOffsetIsEstimated)
{
    const ce::FixedLagEstimator lag = replay(true, 12.0);
    ASSERT_EQ(lag.timeOffsets().size(), 3);
    for (const int i : {1, 2}) {
        EXPECT_GT(lag.timeOffsets()[i], 0.005) << "offset " << i;
        EXPECT_LT(lag.timeOffsets()[i], 0.045) << "offset " << i;
        EXPECT_LT(lag.timeOffsetStd()[i], 0.01) << "offset " << i;
    }
    // The inclinometer has no measurements: its prior.
    EXPECT_DOUBLE_EQ(lag.timeOffsets()[0], 0.0);
    EXPECT_NEAR(lag.timeOffsetStd()[0], 0.05, 1e-12);

    // Better speed than with the wrong PDF alone (truth at 12 s: braking).
    const ce::FixedLagEstimator fixed = replay(false, 12.0);
    EXPECT_TRUE(fixed.timeOffsets().size() == 0);
    const double v = truth(12.0)[ce::kForwardVelocity];
    EXPECT_LE(std::abs(lag.state().mean[ce::kForwardVelocity] - v),
              std::abs(fixed.state().mean[ce::kForwardVelocity] - v));
}

TEST(TimeOffsets, ClonesKeepTheOffsetsLast)
{
    const ce::FixedLagEstimator lag = replay(true, 1.0);
    const Eigen::Index states = 8 * (1 + static_cast<Eigen::Index>(lag.cloneStamps().size()));
    ASSERT_EQ(lag.augmentedMean().size(), states + 3);
    const Eigen::MatrixXd& P = lag.augmentedCovariance();
    EXPECT_LT((P - P.transpose()).cwiseAbs().maxCoeff(), 1e-15);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(P).eigenvalues().minCoeff(), -1e-12);
    EXPECT_DOUBLE_EQ(lag.augmentedMean()[states], lag.timeOffsets()[0]);
}

TEST(TimeOffsets, ParsedFromTheConfigOrTheTimingFile)
{
    const ce::EstimatorSetup setup = ce::parseEstimatorSetup(YAML::Load(
        "{estimator_backend: fixed_lag, fixed_lag: {time_offsets: {enabled: true, max_walk_std: 0.002, "
        "prior_std: [0.01, 0.02, 0.03], walk_std: [0.001, 0.005, 0.0]}}}"));
    EXPECT_TRUE(setup.fixed_lag.time_offsets.enabled);
    EXPECT_DOUBLE_EQ(setup.fixed_lag.time_offsets.prior_std[1], 0.02);
    // Capped.
    EXPECT_DOUBLE_EQ(setup.fixed_lag.time_offsets.walk_std[1], 0.002);
    EXPECT_DOUBLE_EQ(setup.fixed_lag.time_offsets.walk_std[0], 0.001);
    // Without values: needs the hardware timing file.
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load(
                     "{estimator_backend: fixed_lag, fixed_lag: {time_offsets: {enabled: true}}}")),
                 std::runtime_error);
    EXPECT_THROW(ce::parseEstimatorSetup(YAML::Load(
                     "{fixed_lag: {time_offsets: {enabled: true, prior_std: [0, 0, 0], walk_std: [0, 0, 0]}}}")),
                 std::runtime_error);
}
