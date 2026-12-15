// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/learned_delay_model.hpp"
#include "crawler_estimator_core/timing_features.hpp"

namespace ce = crawler_estimator;

namespace
{

const char* kTiming = R"(
stamp_resolution: 0.001
channels:
  gyro: {period: 0.02, device: {constant: 0.002}, bus_wait: {uniform: [0.0, 0.002]}}
  accel: {period: 0.02, device: {constant: 0.003}}
  inclinometer: {period: 0.05}
  inclinometer_accel: {period: 0.05}
  motor_encoder_l: {period: 0.1}
  motor_encoder_r: {period: 0.1}
)";

// Gyro only; bins -1, 0, +1 ms with logits 0, ln 2, 0 (+ 2 x missing excess on the last).
const char* kModel = R"(
type: learned_delay_residual
version: 1
groups:
  imu:
    channels: [gyro]
    bins: {first: -0.001, width: 0.001, count: 3}
    inputs: {features: [f_excess], median: [0.0], scale: [0.001], missing: [f_excess]}
    layers:
      - weights: [[0.0, 0.0], [0.0, 0.0], [0.0, 2.0]]
        bias: [0.0, 0.6931471805599453, 0.0]
)";

ce::TimingMetadata message(ce::MeasurementKind kind, double stamp, bool new_content = true)
{
    ce::TimingMetadata metadata;
    metadata.kind = kind;
    metadata.gateway_stamp = stamp;
    metadata.new_content = new_content;
    return metadata;
}

ce::LearnedDelayConfig config(const char* model = kModel, YAML::Node options = YAML::Node())
{
    options["min_probability"] = 0.0;
    return ce::parseLearnedDelayConfig(YAML::Load(kTiming), YAML::Load(model), options);
}

}  // namespace

TEST(LearnedDelayModel, ResidualAboutTheHardwareMean)
{
    const ce::LearnedDelayConfig learned_config = config();
    ce::LearnedDelayModel learned(learned_config);
    ce::HardwareTimingModel hardware(learned_config.hardware);
    // Before a lattice lock: no excess, so the missing indicator moves mass to +1 ms.
    const auto metadata = message(ce::MeasurementKind::kGyroscope, 1.0);
    const auto expected = hardware.predict(metadata);
    const auto prediction = learned.predict(metadata);
    ASSERT_TRUE(prediction.delay);
    const auto& h = prediction.delay->hypotheses();
    ASSERT_EQ(h.size(), 3u);
    const double mean = expected.delay->mean();
    const double e2 = std::exp(2.0);
    const double total = 1.0 + 2.0 + e2;
    EXPECT_NEAR(h[0].delay, mean - 0.001, 1e-12);
    EXPECT_NEAR(h[2].delay, mean + 0.001, 1e-12);
    EXPECT_NEAR(h[0].probability, 1.0 / total, 1e-9);
    EXPECT_NEAR(h[1].probability, 2.0 / total, 1e-9);
    EXPECT_NEAR(h[2].probability, e2 / total, 1e-9);
    EXPECT_EQ(prediction.sample_id, expected.sample_id);
    EXPECT_TRUE(prediction.features.empty());  // not exported
}

TEST(LearnedDelayModel, MixesInTheHardwarePdf)
{
    std::string model = kModel;
    model.replace(model.find("    channels:"), 0, "    hardware_weight: 0.25\n");
    const ce::LearnedDelayConfig learned_config = config(model.c_str());
    ce::LearnedDelayModel learned(learned_config);
    ce::HardwareTimingModel hardware(learned_config.hardware);
    const auto metadata = message(ce::MeasurementKind::kGyroscope, 1.0);
    const auto expected = hardware.predict(metadata);
    const auto prediction = learned.predict(metadata);
    // Learned mean: hardware mean + (e^2 - 1) / total ms.
    const double e2 = std::exp(2.0);
    const double shift = 0.001 * (e2 - 1.0) / (3.0 + e2);
    EXPECT_NEAR(prediction.delay->mean(), expected.delay->mean() + 0.75 * shift, 1e-9);

    // The option raises the file's weight.
    YAML::Node options;
    options["min_hardware_weight"] = 0.5;
    ce::LearnedDelayModel wider(config(model.c_str(), options));
    EXPECT_NEAR(wider.predict(metadata).delay->mean(), expected.delay->mean() + 0.5 * shift, 1e-9);
}

TEST(LearnedDelayModel, OtherChannelsAndRepeatsKeepTheHardwarePdf)
{
    const ce::LearnedDelayConfig learned_config = config();
    ce::LearnedDelayModel learned(learned_config);
    ce::HardwareTimingModel hardware(learned_config.hardware);
    for (const auto& metadata : {message(ce::MeasurementKind::kImuSpecificForce, 1.0),
                                 message(ce::MeasurementKind::kGyroscope, 1.0),
                                 message(ce::MeasurementKind::kGyroscope, 1.001, false)}) {
        const auto expected = hardware.predict(metadata);
        const auto prediction = learned.predict(metadata);
        if (metadata.kind == ce::MeasurementKind::kGyroscope && metadata.new_content) continue;
        ASSERT_TRUE(prediction.delay);
        EXPECT_EQ(prediction.delay->hypotheses().size(), expected.delay->hypotheses().size());
        EXPECT_NEAR(prediction.delay->mean(), expected.delay->mean(), 1e-12);
        EXPECT_EQ(prediction.sample_id, expected.sample_id);
    }
}

TEST(LearnedDelayModel, ExportsTheFeaturesWhenAsked)
{
    YAML::Node options;
    options["export_features"] = true;
    ce::LearnedDelayModel learned(config(kModel, options));
    const auto prediction = learned.predict(message(ce::MeasurementKind::kGyroscope, 1.0));
    EXPECT_EQ(prediction.features.size(), ce::TimingFeatures::names().size());
}

TEST(LearnedDelayModel, NetworkTransformsItsInputs)
{
    ce::ResidualNetwork network;
    network.index = {0};
    network.median = {1.0};
    network.scale = {2.0};
    network.members.push_back({{1, {1.0, -1.0}, {0.0, 0.0}}});
    // asinh((5 - 1) / 2) on the first logit, minus it on the second.
    const double z = std::asinh(2.0);
    const auto p = network.probabilities({5.0});
    EXPECT_NEAR(p[0], 1.0 / (1.0 + std::exp(-2.0 * z)), 1e-12);
    // Missing: 0.
    const auto q = network.probabilities({std::nan("")});
    EXPECT_NEAR(q[0], 0.5, 1e-12);
}

TEST(LearnedDelayModel, EnsembleAveragesItsMembers)
{
    ce::ResidualNetwork network;
    network.index = {0};
    network.median = {0.0};
    network.scale = {1.0};
    // Logits (ln 3, 0) and (0, ln 3): 3/4 and 1/4, then 1/4 and 3/4.
    network.members.push_back({{1, {0.0, 0.0}, {std::log(3.0), 0.0}}});
    network.members.push_back({{1, {0.0, 0.0}, {0.0, std::log(3.0)}}});
    const auto p = network.probabilities({0.0});
    EXPECT_NEAR(p[0], 0.5, 1e-12);
    EXPECT_NEAR(p[1], 0.5, 1e-12);
}

TEST(LearnedDelayModel, RejectsInvalidFiles)
{
    const auto replace = [](std::string text, const std::string& from, const std::string& to) {
        return text.replace(text.find(from), from.size(), to);
    };
    const std::string model = kModel;
    for (const std::string& bad : {replace(model, "learned_delay_residual", "other"),
                                   replace(model, "f_excess], median", "f_unknown], median"),
                                   replace(model, "count: 3", "count: 4"),
                                   replace(model, "[0.0, 2.0]]", "[0.0, 2.0, 1.0]]"),
                                   replace(model, "channels: [gyro]", "channels: [sonar]"),
                                   replace(model, "scale: [0.001]", "scale: [0.0]"),
                                   replace(model, "    channels:", "    hardware_weight: 1.0\n    channels:")}) {
        EXPECT_THROW(config(bad.c_str()), std::runtime_error) << bad;
    }
}
