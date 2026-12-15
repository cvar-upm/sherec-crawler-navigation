// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "crawler_estimator_core/timed_sensor_history.hpp"

namespace ce = crawler_estimator;

TEST(TimedSensorHistory, IntegratesTheInterpolatedSignal)
{
    ce::TimedSensorHistory history(10.0);
    EXPECT_FALSE(history.integral(0.0, 1.0));
    // Ramp 0 -> 2 over [0, 2], added out of order.
    history.add(2.0, 2.0, 0.0);
    history.add(0.0, 0.0, 0.0);
    history.add(1.0, 1.0, 0.0);
    EXPECT_NEAR(history.integral(0.0, 2.0)->value, 2.0, 1e-12);
    EXPECT_NEAR(history.integral(0.5, 1.5)->value, 1.0, 1e-12);
    EXPECT_NEAR(history.integral(1.5, 0.5)->value, -1.0, 1e-12);
    // Held beyond the samples.
    EXPECT_NEAR(history.integral(2.0, 3.0)->value, 2.0, 1e-12);
    EXPECT_NEAR(history.integral(-1.0, 0.0)->value, 0.0, 1e-12);
    // Mean over [1, 2]: 1.5; at a sample time over a short window: its value.
    EXPECT_NEAR(history.mean(2.0, 1.0)->value, 1.5, 1e-12);
    EXPECT_NEAR(history.mean(1.0, 1e-6)->value, 1.0, 1e-6);
}

TEST(TimedSensorHistory, VarianceFromTheSampleWeights)
{
    ce::TimedSensorHistory history;
    for (int i = 0; i <= 4; ++i) history.add(0.1 * i, 0.0, 1.0);
    // Inner sample over one sample interval: weight 0.1 when centred on it.
    EXPECT_NEAR(history.integral(0.15, 0.25)->variance, 0.075 * 0.075 + 2.0 * 0.0125 * 0.0125, 1e-12);
    // Shared samples correlate the terms: a window minus itself is exactly 0.
    const auto zero = history.integral({{0.0, 0.2, 1.0}, {0.0, 0.2, -1.0}});
    EXPECT_NEAR(zero->value, 0.0, 1e-12);
    EXPECT_NEAR(zero->variance, 0.0, 1e-12);
    // Disjoint windows: the variances add.
    const auto a = history.integral(0.0, 0.1)->variance;
    const auto b = history.integral(0.3, 0.4)->variance;
    EXPECT_NEAR(history.integral({{0.0, 0.1, 1.0}, {0.3, 0.4, -1.0}})->variance, a + b, 1e-12);
}

TEST(TimedSensorHistory, KeepsItsSpan)
{
    ce::TimedSensorHistory history(0.5);
    for (int i = 0; i <= 10; ++i) history.add(0.1 * i, 1.0, 0.0);
    EXPECT_NEAR(history.oldest(), 0.5, 1e-12);
    EXPECT_NEAR(history.latest(), 1.0, 1e-12);
    history.add(std::nan(""), 1.0, 0.0);
    EXPECT_EQ(history.size(), 6u);
}

TEST(StateHistory, InterpolatesWithTheYawWrapped)
{
    ce::StateHistory history(1.0);
    EXPECT_EQ(history.at(0.0), ce::StateVector::Zero());
    ce::PlanarHullState state;
    state.stamp = 1.0;
    state.mean[ce::kYawHull] = 3.0;
    state.mean[ce::kForwardVelocity] = 0.0;
    history.add(state);
    state.stamp = 2.0;
    state.mean[ce::kYawHull] = -3.0;  // 2 pi - 6 rad further
    state.mean[ce::kForwardVelocity] = 1.0;
    history.add(state);
    const ce::StateVector mid = history.at(1.5);
    EXPECT_NEAR(mid[ce::kForwardVelocity], 0.5, 1e-12);
    EXPECT_NEAR(std::abs(mid[ce::kYawHull]), 3.14159265358979323846, 1e-9);
    // Held beyond the states; an older state is ignored.
    EXPECT_NEAR(history.at(5.0)[ce::kForwardVelocity], 1.0, 1e-12);
    state.stamp = 0.5;
    history.add(state);
    EXPECT_NEAR(history.at(0.0)[ce::kForwardVelocity], 0.0, 1e-12);
    // Span.
    state.stamp = 2.6;
    history.add(state);
    EXPECT_EQ(history.size(), 2u);
}
