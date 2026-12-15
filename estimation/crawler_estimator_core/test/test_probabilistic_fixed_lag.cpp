// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/fixed_lag_estimator.hpp"
#include "crawler_estimator_core/math.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

using Pdf = std::shared_ptr<const ce::DiscreteDelayDistribution>;

Pdf pdf(std::vector<ce::DelayHypothesis> hypotheses)
{
    return std::make_shared<const ce::DiscreteDelayDistribution>(std::move(hypotheses));
}

ce::FixedLagEstimator fixedLag(const ce::ProcessNoise& noise = {}, const ce::FixedLagConfig& config = {})
{
    return ce::FixedLagEstimator(config, noise, ce::MotorKinematics{}, ce::SpecificForceParameters{}, 0.0, 10,
                                 ce::SpecificForceParameters{});
}

// On a wall, facing up, accelerating and turning.
ce::StateVector wallState()
{
    ce::StateVector mean = ce::StateVector::Zero();
    mean[ce::kYawHull] = 0.5 * kPi;
    mean[ce::kHullInclination] = 0.5 * kPi;
    mean[ce::kForwardVelocity] = 0.1;
    mean[ce::kForwardAcceleration] = 0.5;
    mean[ce::kYawRate] = 0.05;
    return mean;
}

ce::StateCovariance prior()
{
    ce::StateCovariance covariance = 1e-2 * ce::StateCovariance::Identity();
    covariance(ce::kHullInclination, ce::kHullInclination) = 1e-3;
    return covariance;
}

ce::ManagedMeasurement managed(ce::MeasurementPayload payload, double stamp)
{
    ce::ManagedMeasurement measurement;
    measurement.time.gateway_stamp = measurement.time.effective_stamp = stamp;
    measurement.payload = std::move(payload);
    return measurement;
}

ce::ManagedMeasurement gyro(double stamp, double rate)
{
    return managed(ce::GyroscopeMeasurement{stamp, rate, 1e-4}, stamp);
}

// Left track speed [m/s] -> rpm.
double rpm(double speed) { return speed * 60.0 * 50.0 / (2.0 * kPi * 0.04); }

ce::ManagedMeasurement motor(double stamp, double left_speed, double right_speed)
{
    ce::MotorEncoderMeasurement measurement;
    measurement.stamp = stamp;
    measurement.left_rpm = rpm(left_speed);
    measurement.right_rpm = rpm(right_speed);
    measurement.left_rpm_variance = measurement.right_rpm_variance = 100.0;
    return managed(measurement, stamp);
}

// Gyro every 5 ms up to `until`.
void run(ce::FixedLagEstimator& lag, double until, double start = 0.0)
{
    for (int i = static_cast<int>(std::lround(start / 0.005)) + 1; 0.005 * i <= until + 1e-9; ++i) {
        lag.process(gyro(0.005 * i, 0.05));
    }
}

void expectAugmentedNear(const ce::FixedLagEstimator& actual, const Eigen::VectorXd& mean,
                         const Eigen::MatrixXd& covariance, double tolerance)
{
    ASSERT_EQ(actual.augmentedMean().size(), mean.size());
    EXPECT_LT((actual.augmentedMean() - mean).cwiseAbs().maxCoeff(), tolerance);
    EXPECT_LT((actual.augmentedCovariance() - covariance).cwiseAbs().maxCoeff(), tolerance);
}

}  // namespace

TEST(ProbabilisticFixedLag, DeltaPdfIsTheKnownDelay)
{
    auto known = fixedLag();
    auto delta = fixedLag();
    known.reset(0.0, wallState(), prior());
    delta.reset(0.0, wallState(), prior());
    run(known, 0.2);
    run(delta, 0.2);

    ce::ManagedMeasurement with_time = motor(0.2, 0.15, 0.2);
    with_time.time.track_samples[0] = ce::OracleSample{0.2 - 0.07, 1};
    ce::ManagedMeasurement with_pdf = motor(0.2, 0.15, 0.2);
    with_pdf.time.track_delays[0] = pdf({{0.07, 1.0}});
    EXPECT_EQ(known.process(with_time), ce::MeasurementResult::kApplied);
    EXPECT_EQ(delta.process(with_pdf), ce::MeasurementResult::kApplied);

    EXPECT_EQ(delta.augmentedMean(), known.augmentedMean());
    EXPECT_EQ(delta.augmentedCovariance(), known.augmentedCovariance());
}

// Every hypothesis starts from the same prior; the result is their moment-matched mixture.
TEST(ProbabilisticFixedLag, MixtureOfIndependentUpdates)
{
    const double p = 0.3;
    auto first = fixedLag();
    auto second = fixedLag();
    auto mixture = fixedLag();
    for (auto* lag : {&first, &second, &mixture}) {
        lag->reset(0.0, wallState(), prior());
        run(*lag, 0.2);
    }
    const auto encoder = [](const Pdf& delay) {
        ce::ManagedMeasurement measurement = motor(0.2, 0.18, 0.2);
        measurement.time.track_delays[0] = delay;
        return measurement;
    };
    first.process(encoder(pdf({{0.013, 1.0}})));
    second.process(encoder(pdf({{0.131, 1.0}})));
    EXPECT_EQ(mixture.process(encoder(pdf({{0.013, p}, {0.131, 1.0 - p}}))), ce::MeasurementResult::kApplied);

    const Eigen::VectorXd mean = p * first.augmentedMean() + (1.0 - p) * second.augmentedMean();
    const Eigen::VectorXd d1 = first.augmentedMean() - mean;
    const Eigen::VectorXd d2 = second.augmentedMean() - mean;
    const Eigen::MatrixXd covariance = p * (first.augmentedCovariance() + d1 * d1.transpose()) +
                                       (1.0 - p) * (second.augmentedCovariance() + d2 * d2.transpose());
    expectAugmentedNear(mixture, mean, covariance, 1e-13);

    // The spread between the hypotheses is in the covariance.
    const Eigen::MatrixXd within = p * first.augmentedCovariance() + (1.0 - p) * second.augmentedCovariance();
    EXPECT_GT(mixture.augmentedCovariance()(ce::kForwardVelocity, ce::kForwardVelocity),
              within(ce::kForwardVelocity, ce::kForwardVelocity) + 1e-8);
}

// Hypotheses within collapse_span: one update at their mean time, the time spread as noise; farther apart: the mixture.
TEST(ProbabilisticFixedLag, NarrowHypothesesCollapseToTheMean)
{
    ce::FixedLagConfig config;
    config.collapse_span = 0.01;
    auto at_mean = fixedLag();
    auto collapsed = fixedLag({}, config);
    auto mixture = fixedLag();
    auto wide = fixedLag({}, config);
    for (auto* lag : {&at_mean, &collapsed, &mixture, &wide}) {
        lag->reset(0.0, wallState(), prior());
        run(*lag, 0.2);
    }
    const auto encoder = [](const Pdf& delay) {
        ce::ManagedMeasurement measurement = motor(0.2, 0.18, 0.2);
        measurement.time.track_delays[0] = delay;
        return measurement;
    };
    at_mean.process(encoder(pdf({{0.07, 1.0}})));
    collapsed.process(encoder(pdf({{0.066, 0.5}, {0.074, 0.5}})));
    // Nearly the same mean, a larger variance (the time spread as noise).
    const auto v = [](const ce::FixedLagEstimator& lag) {
        return lag.state().covariance(ce::kForwardVelocity, ce::kForwardVelocity);
    };
    EXPECT_GT(v(collapsed), v(at_mean));
    EXPECT_LT((collapsed.augmentedMean() - at_mean.augmentedMean()).cwiseAbs().maxCoeff(), 1e-3);

    const Pdf spread = pdf({{0.013, 0.3}, {0.131, 0.7}});
    mixture.process(encoder(spread));
    wide.process(encoder(spread));
    // Each a group of its own: the mixture (up to the order of the sums).
    EXPECT_LT((wide.augmentedMean() - mixture.augmentedMean()).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((wide.augmentedCovariance() - mixture.augmentedCovariance()).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(ProbabilisticFixedLag, WiderPdfIsLessCertain)
{
    const double velocity_variance_narrow = [] {
        auto lag = fixedLag();
        lag.reset(0.0, wallState(), prior());
        run(lag, 0.2);
        ce::ManagedMeasurement encoder = motor(0.2, 0.2, 0.2);
        encoder.time.track_delays[0] = encoder.time.track_delays[1] = pdf({{0.06, 1.0}});
        lag.process(encoder);
        return lag.state().covariance(ce::kForwardVelocity, ce::kForwardVelocity);
    }();
    const double velocity_variance_wide = [] {
        auto lag = fixedLag();
        lag.reset(0.0, wallState(), prior());
        run(lag, 0.2);
        ce::ManagedMeasurement encoder = motor(0.2, 0.2, 0.2);
        encoder.time.track_delays[0] = encoder.time.track_delays[1] =
            pdf({{0.0, 0.2}, {0.03, 0.2}, {0.06, 0.2}, {0.09, 0.2}, {0.12, 0.2}});
        lag.process(encoder);
        return lag.state().covariance(ce::kForwardVelocity, ce::kForwardVelocity);
    }();
    EXPECT_GT(velocity_variance_wide, velocity_variance_narrow);
}

TEST(ProbabilisticFixedLag, YawAcrossPi)
{
    // Turning through +-pi while the hypotheses span it.
    ce::StateVector start = wallState();
    start[ce::kYawHull] = kPi - 0.004;
    auto lag = fixedLag();
    lag.reset(0.0, start, prior());
    run(lag, 0.2);
    ASSERT_LT(lag.state().mean[ce::kYawHull], 0.0);

    const ce::SpecificForceModel model{ce::SpecificForceParameters{}};
    ce::SpecificForceMeasurement force;
    force.stamp = 0.2;
    force.specific_force = model.predictMeasurement(lag.state().mean);
    force.variance = 1e-3;
    ce::ManagedMeasurement measurement = managed(force, 0.2);
    measurement.time.delay = pdf({{0.0, 0.25}, {0.1, 0.25}, {0.15, 0.25}, {0.19, 0.25}});

    const double before = lag.state().mean[ce::kYawHull];
    EXPECT_EQ(lag.process(measurement), ce::MeasurementResult::kApplied);
    EXPECT_LT(std::abs(ce::wrapAngle(lag.state().mean[ce::kYawHull] - before)), 0.01);
    for (Eigen::Index block = 0; block < lag.augmentedMean().size(); block += ce::kStateSize) {
        EXPECT_GT(std::abs(lag.augmentedMean()[block + ce::kYawHull]), kPi - 0.02) << "block " << block;
    }
}

TEST(ProbabilisticFixedLag, HypothesesBeyondTheLagAreDropped)
{
    auto inside = fixedLag();
    auto partly = fixedLag();
    for (auto* lag : {&inside, &partly}) {
        lag->reset(0.0, wallState(), prior());
        run(*lag, 0.5);
    }
    const auto rate = [](const Pdf& delay) {
        ce::ManagedMeasurement measurement = gyro(0.5, 0.3);
        measurement.time.delay = delay;
        return measurement;
    };
    inside.process(rate(pdf({{0.05, 1.0}})));
    EXPECT_EQ(partly.process(rate(pdf({{0.05, 0.6}, {0.3, 0.4}}))), ce::MeasurementResult::kApplied);
    EXPECT_EQ(partly.augmentedMean(), inside.augmentedMean());
    EXPECT_EQ(partly.augmentedCovariance(), inside.augmentedCovariance());
    EXPECT_DOUBLE_EQ(partly.probabilityBeyondLag(), 0.4);

    const Eigen::VectorXd before = partly.augmentedMean();
    EXPECT_EQ(partly.process(rate(pdf({{0.3, 0.5}, {0.4, 0.5}}))), ce::MeasurementResult::kTooOld);
    EXPECT_EQ(partly.augmentedMean(), before);
    EXPECT_DOUBLE_EQ(partly.probabilityBeyondLag(), 1.4);
}

// Left and right are two mixtures, one after the other (not the product of their hypotheses).
TEST(ProbabilisticFixedLag, TracksAreIndependentMixtures)
{
    auto together = fixedLag();
    auto apart = fixedLag();
    for (auto* lag : {&together, &apart}) {
        lag->reset(0.0, wallState(), prior());
        run(*lag, 0.2);
    }
    const Pdf left = pdf({{0.01, 0.5}, {0.05, 0.5}});
    const Pdf right = pdf({{0.02, 0.7}, {0.11, 0.3}});

    ce::ManagedMeasurement both = motor(0.2, 0.15, 0.25);
    both.time.track_delays = {left, right};
    EXPECT_EQ(together.process(both), ce::MeasurementResult::kApplied);

    ce::ManagedMeasurement left_only = both;
    left_only.time.track_delays = {left, nullptr};
    ce::ManagedMeasurement right_only = both;
    right_only.time.track_delays = {nullptr, right};
    apart.process(left_only);
    apart.process(right_only);
    expectAugmentedNear(together, apart.augmentedMean(), apart.augmentedCovariance(), 1e-15);
}

TEST(ProbabilisticFixedLag, EachSampleIsUsedOnce)
{
    auto lag = fixedLag();
    lag.reset(0.0, wallState(), prior());
    run(lag, 0.1);

    // With sample ids: a repeated id is not used again.
    ce::ManagedMeasurement rate = gyro(0.1, 0.2);
    rate.time.delay = pdf({{0.002, 0.5}, {0.004, 0.5}});
    rate.time.sample = ce::OracleSample{std::nan(""), 5};
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kApplied);
    const Eigen::VectorXd after = lag.augmentedMean();
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kRepeated);
    EXPECT_EQ(lag.augmentedMean(), after);

    // Without ids: only the track that triggered the message.
    ce::ManagedMeasurement encoder = motor(0.1, 0.3, 0.3);
    encoder.time.track_delays[0] = encoder.time.track_delays[1] = pdf({{0.002, 1.0}});
    encoder.motor_telemetry.emplace();
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kRepeated);
    EXPECT_EQ(lag.augmentedMean(), after);
    encoder.motor_telemetry->right.encoder_fresh = true;
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kApplied);

    // Online ids, when there are no oracle ids.
    ce::ManagedMeasurement online = gyro(0.1, 0.2);
    online.time.sample_id = 6;
    EXPECT_EQ(lag.process(online), ce::MeasurementResult::kApplied);
    EXPECT_EQ(lag.process(online), ce::MeasurementResult::kRepeated);
    ce::ManagedMeasurement tracks = motor(0.1, 0.3, 0.3);
    tracks.time.track_sample_ids = {7, 8};
    EXPECT_EQ(lag.process(tracks), ce::MeasurementResult::kApplied);
    EXPECT_EQ(lag.process(tracks), ce::MeasurementResult::kRepeated);
}

TEST(ProbabilisticFixedLag, CovarianceStaysSymmetricAndPositive)
{
    auto lag = fixedLag();
    lag.reset(0.0, wallState(), prior());
    std::mt19937 random(5);
    std::uniform_real_distribution<double> delay(0.0, 0.25);
    std::uniform_real_distribution<double> weight(0.0, 1.0);
    const auto randomPdf = [&](int size) {
        std::vector<ce::DelayHypothesis> hypotheses;
        for (int i = 0; i < size; ++i) hypotheses.push_back({delay(random), weight(random) + 1e-3});
        return pdf(hypotheses);
    };
    std::normal_distribution<double> noise(0.0, 1.0);
    for (int i = 1; i <= 2000; ++i) {
        const double t = 0.004 * i;
        if (i % 3 == 0) {
            ce::ManagedMeasurement encoder = motor(t, 0.1 + 0.01 * noise(random), 0.12 + 0.01 * noise(random));
            encoder.time.track_delays = {randomPdf(4), randomPdf(4)};
            lag.process(encoder);
        } else {
            ce::ManagedMeasurement rate = gyro(t, 0.05 + 0.01 * noise(random));
            rate.time.delay = randomPdf(6);
            lag.process(rate);
        }
    }
    const Eigen::MatrixXd& P = lag.augmentedCovariance();
    ASSERT_TRUE(P.allFinite());
    EXPECT_LT((P - P.transpose()).cwiseAbs().maxCoeff(), 1e-15);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(P);
    EXPECT_GT(eigen.eigenvalues().minCoeff(), -1e-12);
}

TEST(FixedLag, ZeroYawRateMatchesSequentialEkf)
{
    ce::FixedLagEstimator lag = fixedLag();
    ce::PlanarHullEkf ekf;
    ce::StateCovariance covariance = prior();
    covariance(ce::kYawRate, ce::kGyroBiasZ) = covariance(ce::kGyroBiasZ, ce::kYawRate) = -5e-3;  // gyro: r + b
    lag.reset(1.0, wallState(), covariance);
    ekf.reset(1.0, wallState(), covariance);
    lag.zeroYawRate(1e-6);
    ekf.processZeroYawRate(1e-6);
    EXPECT_NEAR(lag.state().yawRate(), 0.05 * 1e-6 / (1e-2 + 1e-6), 1e-9);
    // The gyro's sum r + b is kept: the bias takes the rate.
    EXPECT_GT(lag.state().gyroBiasZ(), 0.02);
    EXPECT_TRUE(lag.state().mean.isApprox(ekf.state().mean, 1e-12));
    EXPECT_TRUE(lag.state().covariance.isApprox(ekf.state().covariance, 1e-9));
    EXPECT_THROW(lag.zeroYawRate(0.0), std::invalid_argument);
}
