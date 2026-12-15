// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include "crawler_estimator_core/delay_distribution_provider.hpp"

namespace crawler_estimator
{

// What the hardware timing model did for one prediction.
struct TimingPredictionDetails
{
    static constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    std::size_t channel{0};
    int mode{0};                    // 0 hardware prior, 1 lattice, 2 encoder clock
    double excess{kNone};           // [s] of the stamp over the lattice or encoder clock it used
    double lattice_excess{kNone};   // [s] over the lattice, also without a lock
    double lattice_spread{kNone};   // [s] 5-95 % spread of the lattice offsets
    int lattice_samples{0};
    int chain_samples{0};
    double prior_median{0.0};       // [s] hardware prior of the channel
    double prior_std{0.0};
    double period{0.0};             // [s] of the channel, 0 = not periodic
};

// Mean and std of the values of the last `length` seconds.
class RunningWindow
{
public:
    explicit RunningWindow(double length) : length_(length) {}
    void add(double time, double value);
    // Drops the values older than time - length.
    void advance(double time);
    std::size_t count() const { return values_.size(); }
    double mean() const;
    double deviation() const;

private:
    double length_;
    std::deque<std::pair<double, double>> values_;
    double sum_{0.0};
    double squares_{0.0};
};

// Causal features of a timing prediction for a learned delay model, from online information only: the message's
// metadata, the hardware timing model's prediction, and the recent messages of all streams: short windows
// (congestion now) and long ones (seconds: the timing regime, e.g. a timing file that does not fit).
class TimingFeatures
{
public:
    static const std::vector<std::string>& names();

    std::vector<double> compute(const TimingMetadata& metadata, const TimingPrediction& prediction,
                                const TimingPredictionDetails& details);

private:
    struct Stream
    {
        double last_stamp{std::numeric_limits<double>::quiet_NaN()};
        std::deque<double> excess;  // lattice excess of its recent samples
        RunningWindow excess_2s{2.0}, excess_10s{10.0}, spread_10s{10.0}, locked_10s{10.0}, messages_2s{2.0},
            messages_10s{10.0};
    };
    struct Message
    {
        double stamp;
        double excess;  // lattice excess, NaN if none
    };

    std::array<Stream, 6> streams_;
    std::deque<Message> recent_;  // all streams, last 200 ms
    std::deque<std::pair<double, std::uint64_t>> sequences_;  // stamp, sequence (last 200 ms)
    RunningWindow all_excess_2s_{2.0}, all_excess_10s_{10.0}, gaps_10s_{10.0}, burst_10s_{10.0}, gap_1ms_10s_{10.0},
        gap_2ms_10s_{10.0};
    std::deque<std::pair<double, std::uint64_t>> sequences_10s_;
    double last_stamp_{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t last_sequence_{0};
    bool has_sequence_{false};
    int same_stamp_{0};
};

} // namespace crawler_estimator
