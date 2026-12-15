// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include "crawler_estimator_core/timing_features.hpp"

namespace ce = crawler_estimator;

namespace
{

double feature(const std::vector<double>& features, const std::string& name)
{
    const auto& names = ce::TimingFeatures::names();
    return features[static_cast<std::size_t>(std::find(names.begin(), names.end(), name) - names.begin())];
}

ce::TimingMetadata gyro(double stamp, std::uint64_t sequence)
{
    ce::TimingMetadata metadata;
    metadata.gateway_stamp = stamp;
    metadata.sequence = sequence;
    return metadata;
}

}  // namespace

TEST(TimingFeatures, CausalHistoryOfTheStreamAndTheBus)
{
    ce::TimingFeatures features;
    ce::TimingPredictionDetails details;
    details.period = 0.02;
    std::vector<double> last;
    for (int k = 0; k < 20; ++k) {
        details.lattice_excess = 0.001 * k;  // growing excess
        last = features.compute(gyro(0.02 * k, 3 * k), ce::TimingPrediction{}, details);
    }
    ASSERT_EQ(last.size(), ce::TimingFeatures::names().size());
    // History before this message: excess 0.009 .. 0.018 ms over the last 10.
    EXPECT_NEAR(feature(last, "excess_mean_10"), 0.0135, 1e-12);
    EXPECT_NEAR(feature(last, "lattice_excess"), 0.019, 1e-12);
    EXPECT_NEAR(feature(last, "stream_interval"), 0.02, 1e-12);
    EXPECT_NEAR(feature(last, "stream_interval_error"), 0.0, 1e-12);
    // The last 200 ms: 10 earlier messages; 3 gateway outputs per message.
    EXPECT_DOUBLE_EQ(feature(last, "count_200ms"), 10.0);
    EXPECT_DOUBLE_EQ(feature(last, "sequence_gap"), 3.0);
    EXPECT_TRUE(std::isnan(feature(last, "pred_mean")));
}

TEST(TimingFeatures, RunningWindowForgetsOldValues)
{
    ce::RunningWindow window(1.0);
    window.add(0.0, 10.0);
    window.add(0.5, 2.0);
    window.add(1.2, 4.0);  // drops the value at 0.0
    EXPECT_EQ(window.count(), 2u);
    EXPECT_DOUBLE_EQ(window.mean(), 3.0);
    EXPECT_NEAR(window.deviation(), std::sqrt(2.0), 1e-12);
    window.advance(5.0);
    EXPECT_EQ(window.count(), 0u);
    EXPECT_TRUE(std::isnan(window.mean()));
}

TEST(TimingFeatures, LongWindowsSeeTheRegime)
{
    ce::TimingFeatures features;
    ce::TimingPredictionDetails details;
    details.period = 0.02;
    details.mode = 1;
    std::vector<double> last;
    for (int k = 0; k < 600; ++k) {  // 12 s at 50 Hz, the gateway output every 1 ms otherwise
        details.lattice_excess = k % 2 == 0 ? 0.001 : -0.001;
        last = features.compute(gyro(0.02 * k, 20 * k), ce::TimingPrediction{}, details);
    }
    EXPECT_NEAR(feature(last, "rate_10s"), 50.0, 0.2);
    EXPECT_NEAR(feature(last, "excess_std_10s"), 0.001, 1e-5);
    EXPECT_NEAR(feature(last, "locked_fraction_10s"), 1.0, 1e-12);
    EXPECT_NEAR(feature(last, "sequence_rate_10s"), 1000.0, 1.0);
    EXPECT_NEAR(feature(last, "gap_mean_10s"), 0.02, 1e-9);
}

TEST(TimingFeatures, BurstsOnOneStamp)
{
    ce::TimingFeatures features;
    ce::TimingPredictionDetails details;
    features.compute(gyro(1.0, 1), ce::TimingPrediction{}, details);
    details.channel = 1;
    const auto second = features.compute(gyro(1.0, 2), ce::TimingPrediction{}, details);
    EXPECT_DOUBLE_EQ(feature(second, "same_stamp"), 1.0);
    EXPECT_DOUBLE_EQ(feature(second, "interval_any"), 0.0);
    // Another stream: no interval of its own yet.
    EXPECT_TRUE(std::isnan(feature(second, "stream_interval")));
}
