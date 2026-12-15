// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_estimator_core/fixed_lag_estimator.hpp"
#include "crawler_estimator_core/sequential_ekf_estimator.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

ce::FixedLagEstimator fixedLag(const ce::ProcessNoise& noise = {})
{
    return ce::FixedLagEstimator(ce::FixedLagConfig{}, noise, ce::MotorKinematics{},
                                           ce::SpecificForceParameters{}, 0.0, 10, ce::SpecificForceParameters{});
}

// On a wall, facing up, moving.
ce::StateVector wallState()
{
    ce::StateVector mean = ce::StateVector::Zero();
    mean[ce::kYawHull] = 0.5 * kPi;
    mean[ce::kHullInclination] = 0.5 * kPi;
    mean[ce::kForwardVelocity] = 0.1;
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

ce::ManagedMeasurement motor(double stamp, double left_rpm, double right_rpm)
{
    ce::MotorEncoderMeasurement measurement;
    measurement.stamp = stamp;
    measurement.left_rpm = left_rpm;
    measurement.right_rpm = right_rpm;
    measurement.left_rpm_variance = measurement.right_rpm_variance = 100.0;
    return managed(measurement, stamp);
}

// Left track speed [m/s] -> rpm.
double rpm(double speed) { return speed * 60.0 * 50.0 / (2.0 * kPi * 0.04); }

// Mixed measurements without sampling times.
std::vector<ce::ManagedMeasurement> mixedMeasurements(int count)
{
    std::mt19937 random(7);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::vector<ce::ManagedMeasurement> result;
    for (int i = 1; i <= count; ++i) {
        const double t = 0.004 * i;
        switch (i % 5) {
        case 0: result.push_back(gyro(t, 0.05 + 0.01 * noise(random))); break;
        case 1: result.push_back(motor(t, rpm(0.08 + 0.01 * noise(random)), rpm(0.12 + 0.01 * noise(random)))); break;
        case 2: {
            ce::InclinometerMeasurement inclinometer;
            inclinometer.stamp = t;
            inclinometer.angle_x = 0.5 * kPi - 0.01 * std::abs(noise(random));
            inclinometer.angle_y = 0.01 * noise(random);
            inclinometer.angle_z = 0.0;
            inclinometer.direction_variance = 1e-4;
            result.push_back(managed(inclinometer, t));
            break;
        }
        case 3: {
            ce::SpecificForceMeasurement force;
            force.stamp = t;
            force.specific_force = Eigen::Vector3d(9.778 + 0.01 * noise(random), 0.01 * noise(random), 0.0);
            force.variance = 1e-3;
            result.push_back(managed(force, t));
            break;
        }
        default: {
            ce::ImuSpecificForceMeasurement force;
            force.stamp = t;
            force.specific_force = Eigen::Vector3d(9.778 + 0.05 * noise(random), 0.05 * noise(random), 0.0);
            force.variance = 2.5e-3;
            result.push_back(managed(force, t));
            break;
        }
        }
    }
    return result;
}

// Indices of the linear part of the model: v, a, r, gyro bias.
const int kLinear[] = {ce::kForwardVelocity, ce::kForwardAcceleration, ce::kYawRate, ce::kGyroBiasZ};

void expectLinearPartNear(const ce::PlanarHullState& actual, const ce::PlanarHullState& expected, double tolerance)
{
    for (const int i : kLinear) {
        EXPECT_NEAR(actual.mean[i], expected.mean[i], tolerance) << "state " << i;
        for (const int j : kLinear) {
            EXPECT_NEAR(actual.covariance(i, j), expected.covariance(i, j), tolerance) << "covariance " << i << j;
        }
    }
}

}  // namespace

TEST(KnownDelayFixedLag, WithoutSamplingTimesItIsTheSequentialEkf)
{
    ce::SequentialEkfEstimator sequential{ce::PlanarHullEkf{}};
    auto lag = fixedLag();
    sequential.reset(0.0, wallState(), prior());
    lag.reset(0.0, wallState(), prior());

    for (const auto& measurement : mixedMeasurements(500)) {
        ASSERT_EQ(lag.process(measurement), sequential.process(measurement));
    }
    EXPECT_DOUBLE_EQ(lag.state().stamp, sequential.state().stamp);
    EXPECT_LT((lag.state().mean - sequential.state().mean).cwiseAbs().maxCoeff(), 1e-10);
    EXPECT_LT((lag.state().covariance - sequential.state().covariance).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_EQ(lag.cloneStamps().size(), 11u);
    EXPECT_EQ(lag.augmentedMean().size(), 96);
}

TEST(KnownDelayFixedLag, DelayedTrackUpdateEqualsTheInOrderUpdate)
{
    // Gyro every 5 ms; the left encoder sampled at 0.12 s (a clone) arrives at 0.2 s.
    // On the linear part (v, a, r, bias) this is exactly the update in sampling order.
    ce::StateVector mean = wallState();
    mean[ce::kForwardAcceleration] = 0.5;
    ce::PlanarHullEkf in_order;
    in_order.reset(0.0, mean, prior());
    auto lag = fixedLag();
    lag.reset(0.0, mean, prior());

    ce::ManagedMeasurement encoder = motor(0.2, rpm(0.07), rpm(0.5));
    encoder.time.track_samples[0] = ce::OracleSample{0.12, 1};
    const ce::MotorEncoderMeasurement& encoder_payload = std::get<ce::MotorEncoderMeasurement>(encoder.payload);

    for (int i = 1; i <= 40; ++i) {
        const double t = 0.005 * i;
        const ce::ManagedMeasurement rate = gyro(t, 0.05 + 0.002 * std::sin(i));
        ASSERT_EQ(lag.process(rate), ce::MeasurementResult::kApplied);
        in_order.processGyroscope(std::get<ce::GyroscopeMeasurement>(rate.payload));
        if (i == 24) {
            ce::MotorEncoderMeasurement sampled = encoder_payload;
            sampled.stamp = 0.12;
            in_order.processTrackEncoder(
                in_order.motorModel().trackMeasurement(sampled, ce::TrackSide::kLeft, in_order.state().mean));
        }
    }
    ASSERT_NEAR(lag.cloneStamps()[6], 0.12, 1e-12);
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kApplied);

    expectLinearPartNear(lag.state(), in_order.state(), 1e-12);
}

TEST(KnownDelayFixedLag, InterpolatedUpdateIsCloseToTheInOrderUpdate)
{
    // Accelerating at 1 m/s^2 with little jerk; the encoder sampled at 0.13 s (between clones) arrives at 0.2 s.
    ce::ProcessNoise noise;
    noise.forward_jerk_std = 0.1;
    ce::StateVector mean = wallState();
    mean[ce::kForwardVelocity] = 0.0;
    mean[ce::kForwardAcceleration] = 1.0;
    ce::StateCovariance covariance = prior();
    covariance(ce::kForwardAcceleration, ce::kForwardAcceleration) = 1e-6;

    ce::PlanarHullEkf in_order(noise);
    ce::PlanarHullEkf at_arrival(noise);
    auto lag = fixedLag(noise);
    in_order.reset(0.0, mean, covariance);
    at_arrival.reset(0.0, mean, covariance);
    lag.reset(0.0, mean, covariance);

    // Both tracks read 0.15 m/s at 0.13 s; the state believes 0.13 m/s there.
    ce::ManagedMeasurement encoder = motor(0.2, rpm(0.15), rpm(0.15));
    encoder.time.track_samples[0] = ce::OracleSample{0.13, 1};
    encoder.time.track_samples[1] = ce::OracleSample{0.13, 2};
    ce::MotorEncoderMeasurement payload = std::get<ce::MotorEncoderMeasurement>(encoder.payload);

    for (int i = 1; i <= 40; ++i) {
        const double t = 0.005 * i;
        const ce::ManagedMeasurement rate = gyro(t, 0.05);
        lag.process(rate);
        in_order.processGyroscope(std::get<ce::GyroscopeMeasurement>(rate.payload));
        at_arrival.processGyroscope(std::get<ce::GyroscopeMeasurement>(rate.payload));
        if (i == 26) {
            payload.stamp = 0.13;
            in_order.processMotorEncoder(payload);
        }
    }
    payload.stamp = 0.2;
    at_arrival.processMotorEncoder(payload);
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kApplied);

    const double expected = in_order.state().mean[ce::kForwardVelocity];
    const double naive_error = std::abs(at_arrival.state().mean[ce::kForwardVelocity] - expected);
    const double error = std::abs(lag.state().mean[ce::kForwardVelocity] - expected);
    EXPECT_GT(naive_error, 0.03);
    EXPECT_LT(error, 0.05 * naive_error);
}

TEST(KnownDelayFixedLag, EachSampleIsUsedOnce)
{
    auto lag = fixedLag();
    lag.reset(0.0, wallState(), prior());

    ce::ManagedMeasurement rate = gyro(0.01, 0.2);
    rate.time.sample = ce::OracleSample{0.008, 5};
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kApplied);
    const ce::PlanarHullState after_first = lag.state();

    // The same sample again (e.g. a stale gateway payload).
    rate.time.effective_stamp = rate.time.gateway_stamp = 0.01;
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kRepeated);
    EXPECT_EQ(lag.state().mean, after_first.mean);
    EXPECT_EQ(lag.state().covariance, after_first.covariance);

    // A motor message repeating both sides.
    ce::ManagedMeasurement encoder = motor(0.012, 0.0, 0.0);
    encoder.time.track_samples[0] = ce::OracleSample{0.009, 6};
    encoder.time.track_samples[1] = ce::OracleSample{0.009, 7};
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kApplied);
    encoder.time.effective_stamp = encoder.time.gateway_stamp = 0.015;
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kRepeated);
}

TEST(KnownDelayFixedLag, SamplesBeyondTheLagAreTooOld)
{
    auto lag = fixedLag();
    lag.reset(0.0, wallState(), prior());
    for (int i = 1; i <= 100; ++i) lag.process(gyro(0.005 * i, 0.05));

    // Lag of 10 x 20 ms behind the current state; the newest clone is at the current time.
    ASSERT_EQ(lag.cloneStamps().size(), 11u);
    EXPECT_NEAR(lag.state().stamp - lag.cloneStamps().front(), 0.2, 1e-9);

    const ce::PlanarHullState before = lag.state();
    ce::ManagedMeasurement rate = gyro(0.5, 0.3);
    rate.time.sample = ce::OracleSample{lag.cloneStamps().front() - 0.001, 1000};
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kTooOld);
    EXPECT_EQ(lag.state().mean, before.mean);

    // The oldest clone itself is still in.
    rate.time.sample = ce::OracleSample{lag.cloneStamps().front(), 1001};
    EXPECT_EQ(lag.process(rate), ce::MeasurementResult::kApplied);
}

TEST(KnownDelayFixedLag, LeftAndRightUpdateTheirOwnTimes)
{
    // Left sampled at 0.1 s, right at 0.16 s: two updates, at two clones.
    ce::PlanarHullEkf in_order;
    auto lag = fixedLag();
    in_order.reset(0.0, wallState(), prior());
    lag.reset(0.0, wallState(), prior());

    ce::ManagedMeasurement encoder = motor(0.2, rpm(0.06), rpm(0.16));
    encoder.time.track_samples[0] = ce::OracleSample{0.1, 1};
    encoder.time.track_samples[1] = ce::OracleSample{0.16, 2};
    ce::MotorEncoderMeasurement payload = std::get<ce::MotorEncoderMeasurement>(encoder.payload);

    for (int i = 1; i <= 40; ++i) {
        const double t = 0.005 * i;
        const ce::ManagedMeasurement rate = gyro(t, 0.05);
        lag.process(rate);
        in_order.processGyroscope(std::get<ce::GyroscopeMeasurement>(rate.payload));
        if (i == 20 || i == 32) {
            payload.stamp = t;
            const auto side = i == 20 ? ce::TrackSide::kLeft : ce::TrackSide::kRight;
            in_order.processTrackEncoder(in_order.motorModel().trackMeasurement(payload, side, in_order.state().mean));
        }
    }
    EXPECT_EQ(lag.process(encoder), ce::MeasurementResult::kApplied);
    expectLinearPartNear(lag.state(), in_order.state(), 1e-12);
}

TEST(KnownDelayFixedLag, CovarianceStaysSymmetricAndPositive)
{
    auto lag = fixedLag();
    lag.reset(0.0, wallState(), prior());
    std::mt19937 random(3);
    std::uniform_real_distribution<double> delay(0.0, 0.25);
    std::uint64_t id = 0;

    for (auto measurement : mixedMeasurements(2000)) {
        if (measurement.kind() == ce::MeasurementKind::kMotorEncoder) {
            measurement.time.track_samples[0] = ce::OracleSample{measurement.stamp() - delay(random), ++id};
            measurement.time.track_samples[1] = ce::OracleSample{measurement.stamp() - delay(random), ++id};
        } else {
            measurement.time.sample = ce::OracleSample{measurement.stamp() - 0.1 * delay(random), ++id};
        }
        lag.process(measurement);
    }
    const Eigen::MatrixXd& P = lag.augmentedCovariance();
    ASSERT_TRUE(P.allFinite());
    EXPECT_LT((P - P.transpose()).cwiseAbs().maxCoeff(), 1e-15);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(P);
    EXPECT_GT(eigen.eigenvalues().minCoeff(), -1e-12);
    EXPECT_LE(lag.cloneStamps().size(), 11u);
}
