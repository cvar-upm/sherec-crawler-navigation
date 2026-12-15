// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/context_estimator.hpp"

namespace ce = crawler_estimator;

namespace
{

ce::ContextConfig config()
{
    ce::ContextConfig c;
    c.enabled = true;
    c.min_turning = 2.0;
    c.along = {0.6, 2.0, -0.5};
    c.across = {0.1, 0.3, -1.0};
    return c;
}

// Turning in place for `duration` at 10 Hz: tracks -+0.2 m/s, yaw rate of the turn ratio, differential current.
void turn(ce::ContextEstimator& context, double& t, double duration, double ratio, double current,
          bool slipping = false)
{
    const double difference = 0.4;
    for (int i = 0; i < static_cast<int>(duration * 10.0); ++i) {
        t += 0.1;
        context.observe(t, -0.2, 0.2, 2.0 - current, 2.0 + current, ratio * difference / 0.30, slipping);
    }
}

} // namespace

TEST(ContextEstimator, TurnRatioAndCurrentFromTurningInPlace)
{
    ce::ContextEstimator context(config());
    double t = 0.0;
    turn(context, t, 1.0, 0.5, 3.0);
    EXPECT_FALSE(context.ready());
    EXPECT_DOUBLE_EQ(context.turnSlide({0.1, 0.05}).along, 0.1);  // before min_turning: the configured one
    turn(context, t, 2.0, 0.5, 3.0);
    ASSERT_TRUE(context.ready());
    EXPECT_NEAR(context.turnRatio(), 0.5, 1e-9);
    // X = differential current * force per current * efficiency / (m g)
    EXPECT_NEAR(context.turningCurrent(), 3.0 * 62.5 * 0.73 / (15.0 * 9.81), 1e-9);
    const ce::TurnSlide slide = context.turnSlide({0.1, 0.05, 0.002});
    const double x = context.turningCurrent();
    EXPECT_NEAR(slide.along, 0.6 * 0.5 * 0.5 * std::pow(x, -0.5), 1e-9);
    EXPECT_NEAR(slide.across, 0.1 * std::pow(0.5, 0.3) / x, 1e-9);
    EXPECT_DOUBLE_EQ(slide.rate_deadband, 0.002);  // the rest of the configured slide
    EXPECT_FALSE(context.outOfRange());
}

TEST(ContextEstimator, IgnoresSlipStraightDrivingAndStanding)
{
    ce::ContextEstimator context(config());
    double t = 0.0;
    turn(context, t, 3.0, 0.5, 3.0);
    turn(context, t, 3.0, 0.2, 9.0, true);  // slipping: not used
    for (int i = 0; i < 100; ++i) {         // straight, then standing: kept, not forgotten
        t += 0.1;
        context.observe(t, i < 50 ? 0.2 : 0.0, i < 50 ? 0.2 : 0.0, 5.0, 5.0, 0.0, false);
    }
    EXPECT_NEAR(context.turnRatio(), 0.5, 1e-9);
    EXPECT_NEAR(context.turningTime(), 3.0 * (1.0 - 0.0), 0.2);
}

TEST(ContextEstimator, ForgetsOverTurningAndClampsToTheTrainedRange)
{
    ce::ContextConfig c = config();
    c.memory = 5.0;
    ce::ContextEstimator context(c);
    double t = 0.0;
    turn(context, t, 5.0, 0.5, 3.0);
    turn(context, t, 30.0, 0.9, 3.0);  // a new hull: rho 0.9, outside 0.2-0.8
    EXPECT_NEAR(context.turnRatio(), 0.9, 0.01);
    EXPECT_TRUE(context.outOfRange());
    const ce::TurnSlide slide = context.turnSlide({});
    EXPECT_NEAR(slide.along, 0.6 * 0.2 * 0.2 * std::pow(context.turningCurrent(), -0.5), 1e-9);  // rho at 0.8
}

TEST(ContextEstimator, ParsesTheLaws)
{
    const ce::ContextConfig c = ce::parseContextConfig(YAML::Load(
        "{enabled: true, apply: false, mass: 20.0, along: [0.7, 2.3, -0.6], across: [0.09, 0.3, -0.8], "
        "ratio_range: [0.25, 0.75]}"));
    EXPECT_TRUE(c.enabled);
    EXPECT_FALSE(c.apply);
    EXPECT_DOUBLE_EQ(c.mass, 20.0);
    EXPECT_DOUBLE_EQ(c.along.ratio_exponent, 2.3);
    EXPECT_DOUBLE_EQ(c.across.current_exponent, -0.8);
    EXPECT_DOUBLE_EQ(c.ratio_range[0], 0.25);
    EXPECT_THROW(ce::parseContextConfig(YAML::Load("{along: [1.0, 2.0]}")), std::runtime_error);
    EXPECT_THROW(ce::parseContextConfig(YAML::Load("{mass: -1.0}")), std::runtime_error);
    EXPECT_THROW(ce::parseContextConfig(YAML::Load("{ratio_range: [0.5, 1.2]}")), std::runtime_error);
}

TEST(ContextEstimator, NoiseScaleBeforeReadyAndOutOfRange)
{
    ce::ContextConfig c = config();
    c.unready_noise_scale = 3.0;
    c.out_of_range_noise_scale = 2.0;
    ce::ContextEstimator context(c);
    double t = 0.0;
    EXPECT_DOUBLE_EQ(context.turnSlide({0.1, 0.05}).noise_scale, 3.0);
    turn(context, t, 3.0, 0.5, 3.0);
    EXPECT_DOUBLE_EQ(context.turnSlide({0.1, 0.05}).noise_scale, 1.0);
    turn(context, t, 300.0, 0.95, 3.0);  // rho beyond the trained range
    EXPECT_TRUE(context.outOfRange());
    EXPECT_DOUBLE_EQ(context.turnSlide({0.1, 0.05}).noise_scale, 2.0);
    c.apply = false;
    EXPECT_DOUBLE_EQ(ce::ContextEstimator(c).turnSlide({0.1, 0.05}).noise_scale, 1.0);
}
