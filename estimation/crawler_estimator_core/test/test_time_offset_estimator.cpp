// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "crawler_estimator_core/time_offset_estimator.hpp"

namespace ce = crawler_estimator;

namespace
{

// Forward acceleration with smooth changes; its integral; a slow turn.
double acceleration(double t) { return 0.3 * std::sin(1.3 * t) + 0.2 * std::sin(3.1 * t); }
double speed(double t) { return 0.3 / 1.3 * (1.0 - std::cos(1.3 * t)) + 0.2 / 3.1 * (1.0 - std::cos(3.1 * t)); }
double yawRate(double t) { return 0.2 * std::sin(0.7 * t); }
Eigen::Vector3d force(double t) { return Eigen::Vector3d(acceleration(t), 9.0 + 0.5 * std::cos(0.9 * t), 0.5); }

struct Run
{
    double inclinometer_offset{0.0};
    double track_offset{0.0};
    bool moving{true};
};

ce::TimeOffsetEstimator estimate(const Run& run)
{
    ce::TimeOffsetEstimatorConfig config;
    config.enabled = true;
    ce::MotorKinematics kinematics;
    const double tau = 0.01;
    ce::TimeOffsetEstimator estimator(config, kinematics, tau);
    const auto at = [&run](double t) { return run.moving ? t : 0.0; };
    for (int i = 0; i < 1000; ++i) {
        const double t = 0.02 * i;  // IMU at 50 Hz
        estimator.addGyro(t, yawRate(at(t)));
        estimator.addImu(t, force(at(t)), acceleration(at(t)));
        if (i % 2 == 0) {
            // Sampled offset earlier than believed; the inclinometer lags by its filter.
            const double sampled = t - run.inclinometer_offset;
            estimator.addInclinometer(t, force(at(sampled - tau)) + Eigen::Vector3d(0.05, -0.02, 0.0));
        }
        if (i % 5 == 0) {
            const double sampled = t - run.track_offset;
            const double half = 0.5 * kinematics.track_separation;
            estimator.addTrack(ce::TrackSide::kLeft, t, speed(at(sampled)) - half * yawRate(at(sampled)), false);
            estimator.addTrack(ce::TrackSide::kRight, t, speed(at(sampled)) + half * yawRate(at(sampled)), false);
        }
        estimator.update(t);
    }
    return estimator;
}

}  // namespace

TEST(TimeOffsetEstimator, FindsTheOffsets)
{
    const ce::TimeOffsetEstimator estimator = estimate({0.012, -0.02, true});
    EXPECT_NEAR(estimator.offset(0), 0.012, 0.002);
    EXPECT_NEAR(estimator.offset(1), -0.02, 0.003);
    EXPECT_NEAR(estimator.offset(2), -0.02, 0.003);
    EXPECT_LT(estimator.std(0), 0.003);
    EXPECT_GT(estimator.samples(1), 10);
}

TEST(TimeOffsetEstimator, NoMotionKeepsThePrior)
{
    const ce::TimeOffsetEstimator estimator = estimate({0.012, -0.02, false});
    for (std::size_t group = 0; group < ce::kOffsetGroupCount; ++group) {
        EXPECT_NEAR(estimator.offset(group), 0.0, 0.002) << "group " << group;
        EXPECT_GT(estimator.std(group), 0.015) << "group " << group;
    }
}

TEST(TimeOffsetEstimator, SlippingTracksAreNotUsed)
{
    ce::TimeOffsetEstimatorConfig config;
    config.enabled = true;
    ce::TimeOffsetEstimator estimator(config, ce::MotorKinematics{}, 0.0);
    for (int i = 0; i < 1000; ++i) {
        const double t = 0.02 * i;
        estimator.addGyro(t, 0.0);
        estimator.addImu(t, force(t), acceleration(t));
        if (i % 5 == 0) estimator.addTrack(ce::TrackSide::kLeft, t, 5.0 * std::sin(t), true);
        estimator.update(t);
    }
    EXPECT_EQ(estimator.samples(1), 0);
    EXPECT_DOUBLE_EQ(estimator.offset(1), 0.0);
}
