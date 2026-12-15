// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <random>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/hardware_timing_model.hpp"

namespace ce = crawler_estimator;

namespace
{

// Gyro: age 0..1 ms, device 1 ms, bus idle or ~2 ms, frame 0.8 ms; 1 ms stamps.
const char* kTiming = R"(
stamp_resolution: 0.001
channels:
  gyro:
    period: 0.02
    sample_age: {uniform: [0.0, 0.001]}
    device: {constant: 0.001}
    bus_wait: {idle: 0.5, gamma: [0.002, 0.0005]}
    frame: {constant: 0.0008}
  accel: {period: 0.02}
  inclinometer: {period: 0.05}
  inclinometer_accel: {period: 0.05}
  motor_encoder_l: {period: 0.1}
  motor_encoder_r: {period: 0.1}
)";

ce::HardwareTimingModel model(bool lattice = true)
{
    YAML::Node options;
    options["lattice"] = lattice;
    options["min_probability"] = 0.0;
    return ce::HardwareTimingModel(ce::parseHardwareTimingConfig(YAML::Load(kTiming), options));
}

ce::TimingMetadata gyro(double stamp)
{
    ce::TimingMetadata metadata;
    metadata.kind = ce::MeasurementKind::kGyroscope;
    metadata.gateway_stamp = stamp;
    return metadata;
}

}  // namespace

TEST(HardwareTimingModel, PriorIsTheSumOfTheComponents)
{
    const auto prior = model().prior(0);
    double total = 0.0;
    for (const auto& h : prior->hypotheses()) total += h.probability;
    EXPECT_NEAR(total, 1.0, 1e-12);
    // 0.5 + 1 + 0.5 * 2 + 0.8 - 0.5 (stamp rounding) ms.
    EXPECT_NEAR(prior->mean(), 0.0028, 2e-4);
    EXPECT_GE(prior->hypotheses().front().delay, 0.0);
}

TEST(HardwareTimingModel, IdealTimingIsNoDelay)
{
    const auto ideal = ce::HardwareTimingModel(ce::parseHardwareTimingConfig(
        YAML::Load("{stamp_resolution: 0, channels: {gyro: {}, accel: {}, inclinometer: {}, inclinometer_accel: {},"
                   " motor_encoder_l: {}, motor_encoder_r: {}}}"), YAML::Node()));
    ASSERT_EQ(ideal.prior(3)->hypotheses().size(), 1u);
    EXPECT_DOUBLE_EQ(ideal.prior(3)->hypotheses().front().delay, 0.0);
}

TEST(HardwareTimingModel, LatticeNarrowsThePdfAroundTheTruth)
{
    auto timing = model();
    std::mt19937 random(1);
    std::uniform_real_distribution<double> age(0.0, 0.001);
    std::bernoulli_distribution busy(0.5);
    std::gamma_distribution<double> wait(16.0, 0.002 / 16.0);
    double crps_prior = 0.0, crps_lattice = 0.0;
    int locked = 0;
    for (int k = 0; k < 400; ++k) {
        // Read every 20 ms; sampled before the read, stamped after it (floored to 1 ms).
        const double read = 0.3 + 0.02 * k;
        const double sampled = read - age(random);
        const double transport = 0.001 + (busy(random) ? wait(random) : 0.0) + 0.0008;
        const double stamp = std::floor((read + transport) * 1000.0) / 1000.0;
        const ce::TimingPrediction prediction = timing.predict(gyro(stamp));
        if (k < 100) continue;
        const double delay = stamp - sampled;
        crps_prior += timing.prior(0)->crps(delay);
        crps_lattice += prediction.delay->crps(delay);
        locked += timing.locked();
    }
    EXPECT_EQ(locked, 300);
    EXPECT_LT(crps_lattice, 0.8 * crps_prior);
}

TEST(HardwareTimingModel, OffsetUncertaintyWidensTheLockedPdf)
{
    YAML::Node timing = YAML::Load(kTiming);
    YAML::Node options;
    options["min_probability"] = 0.0;
    double stds[2] = {0.0, 0.0};
    for (int run = 0; run < 2; ++run) {
        timing["channels"]["gyro"]["offset_std"] = run == 0 ? 0.0 : 0.001;
        ce::HardwareTimingModel model(ce::parseHardwareTimingConfig(timing, options));
        ce::TimingPrediction prediction;
        for (int k = 0; k < 60; ++k) prediction = model.predict(gyro(0.3 + 0.02 * k + 0.002));
        ASSERT_TRUE(model.locked());
        stds[run] = prediction.delay->standardDeviation();
    }
    // Small enough to stay clear of delay 0.
    EXPECT_NEAR(stds[1], std::sqrt(stds[0] * stds[0] + 0.001 * 0.001), 1e-4);
    timing["channels"]["gyro"]["offset_std"] = -1.0;
    EXPECT_THROW(ce::parseHardwareTimingConfig(timing, options), std::runtime_error);
}

TEST(HardwareTimingModel, NoLockWhenTheJitterHidesTheIndex)
{
    auto timing = model();
    std::mt19937 random(2);
    std::uniform_real_distribution<double> jitter(0.0, 0.03);  // over half a period
    int locked = 0;
    for (int k = 0; k < 300; ++k) {
        timing.predict(gyro(0.3 + 0.02 * k + jitter(random)));
        locked += timing.locked();
    }
    EXPECT_EQ(locked, 0);
}

// Motor samples every 100 ms at 600 rpm, stamped 20..80 ms later: the lattice cannot lock, the counts can.
TEST(HardwareTimingModel, EncoderClockKeepsTheIndicesUnderJitter)
{
    YAML::Node timing = YAML::Load(kTiming);
    timing["channels"]["motor_encoder_l"] =
        YAML::Load("{period: 0.1, device: {uniform: [0.02, 0.08]}, counts_per_rev: 16384, velocity_window: 0.0}");
    YAML::Node options;
    options["min_probability"] = 0.0;
    std::mt19937 random(4);
    std::uniform_real_distribution<double> transport(0.02, 0.08);
    double error_lattice = 0.0, error_clock = 0.0;
    int clocked = 0;
    for (const bool clock : {false, true}) {
        options["encoder_clock"] = clock;
        ce::HardwareTimingModel model(ce::parseHardwareTimingConfig(timing, options));
        for (int k = 0; k < 200; ++k) {
            const double sampled = 1.0 + 0.1 * k;
            ce::TimingMetadata metadata;
            metadata.kind = ce::MeasurementKind::kMotorEncoder;
            metadata.track = ce::TrackSide::kLeft;
            metadata.gateway_stamp = std::floor((sampled + transport(random)) * 1000.0) / 1000.0;
            metadata.encoder_rpm = 600.0;
            metadata.encoder_position = static_cast<std::int64_t>(std::llround(sampled * 10.0 * 16384.0));
            const ce::TimingPrediction prediction = model.predict(metadata);
            if (k < 60) continue;
            const double error = std::abs(prediction.delay->mean() - (metadata.gateway_stamp - sampled));
            (clock ? error_clock : error_lattice) += error / 140.0;
            clocked += model.onEncoderClock();
        }
    }
    // Mostly: the lattice locks now and then (the jitter spread is near half a period).
    EXPECT_GT(clocked, 100);
    // Hardware prior alone: about the transport spread; on the clock: the median transport is known.
    EXPECT_GT(error_lattice, 0.01);
    EXPECT_LT(error_clock, 0.5 * error_lattice);
}

TEST(HardwareTimingModel, TimeJumpsRestartTheLattice)
{
    auto timing = model();
    for (int k = 0; k < 60; ++k) timing.predict(gyro(10.0 + 0.02 * k + 0.002));
    ASSERT_TRUE(timing.locked());
    // Stamps back to the start (e.g. a replayed bag), with another phase: no lock until the window refills.
    int locked = 0;
    for (int k = 0; k < 49; ++k) {
        timing.predict(gyro(1.0 + 0.02 * k + 0.009));
        locked += timing.locked();
    }
    EXPECT_EQ(locked, 0);
    timing.predict(gyro(1.0 + 0.02 * 49 + 0.009));
    EXPECT_TRUE(timing.locked());
}

TEST(HardwareTimingModel, RepeatsKeepTheirIdAndUseThePrior)
{
    auto timing = model();
    ce::TimingMetadata first = gyro(0.3);
    ce::TimingMetadata repeat = gyro(0.301);
    repeat.new_content = false;
    const auto a = timing.predict(first);
    const auto b = timing.predict(repeat);
    EXPECT_EQ(a.sample_id, b.sample_id);
    EXPECT_EQ(b.delay, timing.prior(0));
}

TEST(HardwareTimingModel, RejectsInvalidFiles)
{
    YAML::Node timing = YAML::Load(kTiming);
    timing["channels"].remove("accel");
    EXPECT_THROW(ce::parseHardwareTimingConfig(timing, YAML::Node()), std::runtime_error);
    timing = YAML::Load(kTiming);
    timing["channels"]["gyro"]["device"] = YAML::Load("{uniform: [0.002, 0.001]}");
    EXPECT_THROW(ce::parseHardwareTimingConfig(timing, YAML::Node()), std::runtime_error);
    EXPECT_THROW(ce::parseHardwareTimingConfig(YAML::Load(kTiming), YAML::Load("{lattice_window: 3}")),
                 std::runtime_error);
}
