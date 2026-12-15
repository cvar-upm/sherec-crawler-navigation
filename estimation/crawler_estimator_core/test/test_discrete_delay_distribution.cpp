// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/static_delay_model.hpp"
#include "crawler_estimator_core/discrete_delay_distribution.hpp"

namespace ce = crawler_estimator;

namespace
{

double total(const ce::DiscreteDelayDistribution& distribution)
{
    double sum = 0.0;
    for (const auto& hypothesis : distribution.hypotheses()) sum += hypothesis.probability;
    return sum;
}

const char* kPdfs = R"(
gyro: {delay: [0.002, 0.003], probability: [3, 1]}
accel: {delay: [0.002], probability: [1]}
inclinometer: {delay: [0.003], probability: [1]}
inclinometer_accel: {delay: [0.005, 0.006], probability: [0.5, 0.5]}
motor_encoder_l: {delay: [0.001, 0.010, 0.050], probability: [0.9, 0.0995, 0.0005]}
motor_encoder_r: {delay: [0.001], probability: [1]}
)";

} // namespace

TEST(DiscreteDelayDistribution, SortsMergesAndNormalizes)
{
    const ce::DiscreteDelayDistribution distribution({{0.003, 1.0}, {0.001, 2.0}, {0.003, 1.0}, {0.002, 0.0}});
    ASSERT_EQ(distribution.hypotheses().size(), 2u);
    EXPECT_DOUBLE_EQ(distribution.hypotheses()[0].delay, 0.001);
    EXPECT_DOUBLE_EQ(distribution.hypotheses()[0].probability, 0.5);
    EXPECT_DOUBLE_EQ(distribution.hypotheses()[1].delay, 0.003);
    EXPECT_DOUBLE_EQ(distribution.hypotheses()[1].probability, 0.5);
    EXPECT_DOUBLE_EQ(distribution.mean(), 0.002);
    EXPECT_DOUBLE_EQ(distribution.standardDeviation(), 0.001);
}

TEST(DiscreteDelayDistribution, QuantilesAndScore)
{
    const ce::DiscreteDelayDistribution distribution({{0.001, 0.1}, {0.002, 0.8}, {0.010, 0.1}});
    EXPECT_DOUBLE_EQ(distribution.quantile(0.05), 0.001);
    EXPECT_DOUBLE_EQ(distribution.quantile(0.5), 0.002);
    EXPECT_DOUBLE_EQ(distribution.quantile(0.95), 0.010);

    // A point mass scores its distance.
    EXPECT_NEAR(ce::DiscreteDelayDistribution::delta(0.002).crps(0.005), 0.003, 1e-15);
    EXPECT_NEAR(ce::DiscreteDelayDistribution::delta(0.002).crps(0.002), 0.0, 1e-15);
    // Two equal points: E|D - d| - E|D - D'| / 2 = 0.5 * 0.002 - 0.5 * 0.5 * 0.002.
    EXPECT_NEAR(ce::DiscreteDelayDistribution({{0.0, 0.5}, {0.002, 0.5}}).crps(0.0), 0.0005, 1e-15);
    // Better centred, better score.
    EXPECT_LT(distribution.crps(0.002), distribution.crps(0.008));

    EXPECT_DOUBLE_EQ(distribution.cdf(0.0005), 0.0);
    EXPECT_DOUBLE_EQ(distribution.cdf(0.002), 0.1 + 0.4);
    EXPECT_DOUBLE_EQ(distribution.cdf(0.02), 1.0);
    EXPECT_DOUBLE_EQ(distribution.probabilityNear(0.0015, 0.001), 0.9);
    EXPECT_DOUBLE_EQ(distribution.probabilityNear(0.005, 0.001), 0.0);
}

TEST(DiscreteDelayDistribution, RejectsInvalidInput)
{
    using H = std::vector<ce::DelayHypothesis>;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{}), std::invalid_argument);
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{{0.001, 0.0}}), std::invalid_argument);
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{{-0.001, 1.0}}), std::invalid_argument);
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{{nan, 1.0}}), std::invalid_argument);
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{{0.001, -1.0}}), std::invalid_argument);
    EXPECT_THROW(ce::DiscreteDelayDistribution(H{{0.001, nan}}), std::invalid_argument);
}

TEST(DiscreteDelayDistribution, ShiftAndSpread)
{
    const ce::DiscreteDelayDistribution distribution({{0.002, 0.5}, {0.004, 0.5}});

    const auto shifted = distribution.transformed(0.010, 1.0);
    EXPECT_NEAR(shifted.mean(), 0.013, 1e-15);
    EXPECT_NEAR(shifted.standardDeviation(), 0.001, 1e-15);

    const auto wide = distribution.transformed(0.0, 3.0);
    EXPECT_NEAR(wide.mean(), 0.003, 1e-15);
    EXPECT_NEAR(wide.standardDeviation(), 0.003, 1e-15);
    // Delays below zero are clamped.
    EXPECT_DOUBLE_EQ(wide.hypotheses().front().delay, 0.0);

    // Zero spread: the mean.
    const auto narrow = distribution.transformed(0.0, 0.0);
    ASSERT_EQ(narrow.hypotheses().size(), 1u);
    EXPECT_NEAR(narrow.hypotheses().front().delay, 0.003, 1e-15);
}

TEST(DiscreteDelayDistribution, PruningKeepsTheLargestAndRenormalizes)
{
    const ce::DiscreteDelayDistribution distribution({{0.001, 0.6}, {0.002, 0.3999}, {0.050, 0.0001}});
    const auto pruned = distribution.pruned(1e-3);
    ASSERT_EQ(pruned.hypotheses().size(), 2u);
    EXPECT_NEAR(total(pruned), 1.0, 1e-15);
    EXPECT_NEAR(pruned.hypotheses()[0].probability, 0.6 / 0.9999, 1e-15);

    const auto only = distribution.pruned(0.9);
    ASSERT_EQ(only.hypotheses().size(), 1u);
    EXPECT_DOUBLE_EQ(only.hypotheses().front().delay, 0.001);
}

TEST(StaticDelayModel, AttachesTheChannelPdfs)
{
    ce::StaticDelayModel model(YAML::Load(kPdfs), ce::StaticDelayModelConfig{});
    const auto left = model.track(ce::TrackSide::kLeft);
    // 0.0005 is pruned at the default 1e-3.
    ASSERT_EQ(left->hypotheses().size(), 2u);
    EXPECT_NEAR(total(*left), 1.0, 1e-15);
    EXPECT_NEAR(model.distribution(ce::MeasurementKind::kGyroscope)->mean(), 0.00225, 1e-15);

    ce::ManagedMeasurement gyro;
    gyro.payload = ce::GyroscopeMeasurement{};
    ce::annotateTiming(model, gyro);
    EXPECT_EQ(gyro.time.delay, model.distribution(ce::MeasurementKind::kGyroscope));

    ce::ManagedMeasurement motor;
    motor.payload = ce::MotorEncoderMeasurement{};
    ce::annotateTiming(model, motor);
    EXPECT_FALSE(motor.time.delay);
    EXPECT_EQ(motor.time.track_delays[0], left);
    EXPECT_EQ(motor.time.track_delays[1], model.track(ce::TrackSide::kRight));

    // Held encoder speeds have no sampling time.
    ce::ManagedMeasurement held;
    held.payload = ce::MotorEncoderMeasurement{};
    held.origin = ce::MeasurementOrigin::kSyntheticHold;
    ce::annotateTiming(model, held);
    EXPECT_FALSE(held.time.track_delays[0]);
}

TEST(StaticDelayModel, MeanModeIsOneHypothesis)
{
    ce::StaticDelayModelConfig config;
    config.mode = ce::StaticDelayModelConfig::Mode::kMean;
    config.shift = 0.001;
    ce::StaticDelayModel model(YAML::Load(kPdfs), config);
    const auto gyro = model.distribution(ce::MeasurementKind::kGyroscope);
    ASSERT_EQ(gyro->hypotheses().size(), 1u);
    EXPECT_NEAR(gyro->hypotheses().front().delay, 0.00325, 1e-15);
}

TEST(StaticDelayModel, RejectsMissingChannels)
{
    YAML::Node pdfs = YAML::Load(kPdfs);
    pdfs.remove("accel");
    EXPECT_THROW(ce::StaticDelayModel(pdfs, ce::StaticDelayModelConfig{}), std::runtime_error);
    pdfs = YAML::Load(kPdfs);
    pdfs["gyro"]["probability"].push_back(1.0);
    EXPECT_THROW(ce::StaticDelayModel(pdfs, ce::StaticDelayModelConfig{}), std::runtime_error);
}

TEST(DelayDistributionProvider, ParsesTheType)
{
    EXPECT_EQ(ce::parseDelayModel(YAML::Node(), "").type, ce::DelayModelSetup::Type::kNone);
    EXPECT_EQ(ce::parseDelayModel(YAML::Load("{type: none, pdf_file: x.yaml}"), "").type,
              ce::DelayModelSetup::Type::kNone);
    EXPECT_FALSE(ce::makeDelayProvider(ce::DelayModelSetup{}));
    EXPECT_THROW(ce::parseDelayModel(YAML::Load("{type: learned}"), ""), std::runtime_error);
    EXPECT_THROW(ce::parseDelayModel(YAML::Load("{type: static, pdf_file: ''}"), ""), std::runtime_error);
    EXPECT_THROW(ce::parseStaticDelayModelConfig(YAML::Load("{mode: median}")), std::runtime_error);

    ce::DelayModelSetup setup;
    setup.type = ce::DelayModelSetup::Type::kStatic;
    setup.config = YAML::Load("{mode: mean}");
    setup.config["pdfs"] = YAML::Load(kPdfs);
    const auto provider = ce::makeDelayProvider(setup);
    ASSERT_TRUE(provider);
    ce::ManagedMeasurement gyro;
    gyro.payload = ce::GyroscopeMeasurement{};
    ce::annotateTiming(*provider, gyro);
    ASSERT_TRUE(gyro.time.delay);
    EXPECT_EQ(gyro.time.delay->hypotheses().size(), 1u);
}
