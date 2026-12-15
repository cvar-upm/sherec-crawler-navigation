// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/timing_features.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace crawler_estimator
{

namespace
{

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kRecent = 0.2;  // [s] window of the congestion features

double mean(const std::deque<double>& values, std::size_t last)
{
    const std::size_t n = std::min(last, values.size());
    if (n == 0) return kNan;
    return std::accumulate(values.end() - static_cast<std::ptrdiff_t>(n), values.end(), 0.0) / static_cast<double>(n);
}

double deviation(const std::deque<double>& values, std::size_t last)
{
    const std::size_t n = std::min(last, values.size());
    if (n < 2) return kNan;
    const double m = mean(values, last);
    double sum = 0.0;
    for (auto it = values.end() - static_cast<std::ptrdiff_t>(n); it != values.end(); ++it) sum += (*it - m) * (*it - m);
    return std::sqrt(sum / static_cast<double>(n - 1));
}

} // namespace

void RunningWindow::add(double time, double value)
{
    advance(time);
    values_.emplace_back(time, value);
    sum_ += value;
    squares_ += value * value;
}

void RunningWindow::advance(double time)
{
    while (!values_.empty() && values_.front().first < time - length_) {
        sum_ -= values_.front().second;
        squares_ -= values_.front().second * values_.front().second;
        values_.pop_front();
    }
    if (values_.empty()) sum_ = squares_ = 0.0;  // no drift of the sums
}

double RunningWindow::mean() const
{
    return values_.empty() ? kNan : sum_ / static_cast<double>(values_.size());
}

double RunningWindow::deviation() const
{
    const double n = static_cast<double>(values_.size());
    if (n < 2) return kNan;
    return std::sqrt(std::max(0.0, (squares_ - sum_ * sum_ / n) / (n - 1.0)));
}

const std::vector<std::string>& TimingFeatures::names()
{
    static const std::vector<std::string> names = {
        "channel", "mode", "excess", "lattice_excess", "lattice_spread", "lattice_samples", "chain_samples",
        "prior_median", "prior_std", "pred_mean", "pred_std", "new_content",
        "stream_interval", "stream_interval_error", "excess_mean_10", "excess_std_10", "excess_mean_50",
        "all_excess_mean_200ms", "all_excess_max_200ms", "all_excess_count_200ms",
        "count_10ms", "count_50ms", "count_200ms", "sequence_gap", "sequence_rate_200ms", "interval_any", "same_stamp",
        // Long windows.
        "excess_mean_2s", "excess_std_2s", "excess_mean_10s", "excess_std_10s", "spread_mean_10s",
        "locked_fraction_10s", "rate_2s", "rate_10s", "all_excess_std_2s", "all_excess_std_10s",
        "sequence_rate_10s", "burst_fraction_10s", "gap_1ms_fraction_10s", "gap_2ms_fraction_10s", "gap_mean_10s",
    };
    return names;
}

std::vector<double> TimingFeatures::compute(const TimingMetadata& metadata, const TimingPrediction& prediction,
                                            const TimingPredictionDetails& details)
{
    const double stamp = metadata.gateway_stamp;
    Stream& stream = streams_[details.channel];

    // This stream: interval to its previous sample, against whole periods.
    const double interval = stamp - stream.last_stamp;
    double interval_error = kNan;
    if (std::isfinite(interval) && details.period > 0.0) {
        interval_error = interval - std::max(1.0, std::round(interval / details.period)) * details.period;
    }
    if (metadata.new_content) stream.last_stamp = stamp;
    const double excess_mean_10 = mean(stream.excess, 10);
    const double excess_std_10 = deviation(stream.excess, 10);
    const double excess_mean_50 = mean(stream.excess, 50);
    if (std::isfinite(details.lattice_excess)) {
        stream.excess.push_back(details.lattice_excess);
        if (stream.excess.size() > 50) stream.excess.pop_front();
    }

    // All streams: recent messages and their lattice excess (a busy bus delays them all).
    while (!recent_.empty() && recent_.front().stamp < stamp - kRecent) recent_.pop_front();
    double excess_sum = 0.0, excess_max = kNan;
    int excess_count = 0, count_10 = 0, count_50 = 0;
    for (const Message& message : recent_) {
        if (message.stamp >= stamp - 0.01) ++count_10;
        if (message.stamp >= stamp - 0.05) ++count_50;
        if (!std::isfinite(message.excess)) continue;
        excess_sum += message.excess;
        excess_max = std::isfinite(excess_max) ? std::max(excess_max, message.excess) : message.excess;
        ++excess_count;
    }
    const double count_200 = static_cast<double>(recent_.size());
    recent_.push_back({stamp, details.lattice_excess});

    // Gateway outputs (all its channels, also those not used here): sequence gaps and rate.
    const double sequence_gap = has_sequence_ ? static_cast<double>(metadata.sequence) -
                                                    static_cast<double>(last_sequence_) : kNan;
    while (!sequences_.empty() && sequences_.front().first < stamp - kRecent) sequences_.pop_front();
    const double sequence_rate = sequences_.empty() ? kNan
                                                    : static_cast<double>(metadata.sequence) -
                                                          static_cast<double>(sequences_.front().second);
    sequences_.emplace_back(stamp, metadata.sequence);
    last_sequence_ = metadata.sequence;
    has_sequence_ = true;

    const double interval_any = stamp - last_stamp_;
    same_stamp_ = std::isfinite(interval_any) && std::abs(interval_any) < 1e-9 ? same_stamp_ + 1 : 0;
    last_stamp_ = stamp;

    // Long windows, before this message: this stream's jitter, locks and rate; all streams' jitter; the gaps
    // between gateway outputs (back to back frames: 0, 1 or 2 ms apart depending on the bus) and their rate.
    for (RunningWindow* window : {&stream.excess_2s, &stream.excess_10s, &stream.spread_10s, &stream.locked_10s,
                                  &stream.messages_2s, &stream.messages_10s, &all_excess_2s_, &all_excess_10s_,
                                  &gaps_10s_, &burst_10s_, &gap_1ms_10s_, &gap_2ms_10s_}) {
        window->advance(stamp);
    }
    while (!sequences_10s_.empty() && sequences_10s_.front().first < stamp - 10.0) sequences_10s_.pop_front();
    const double sequence_rate_10s =
        sequences_10s_.size() < 2 ? kNan
                                  : (static_cast<double>(metadata.sequence) - static_cast<double>(sequences_10s_.front().second)) /
                                        std::max(1e-3, stamp - sequences_10s_.front().first);
    const std::vector<double> long_window = {
        stream.excess_2s.mean(), stream.excess_2s.deviation(), stream.excess_10s.mean(), stream.excess_10s.deviation(),
        stream.spread_10s.mean(), stream.locked_10s.mean(),
        static_cast<double>(stream.messages_2s.count()) / 2.0, static_cast<double>(stream.messages_10s.count()) / 10.0,
        all_excess_2s_.deviation(), all_excess_10s_.deviation(), sequence_rate_10s, burst_10s_.mean(),
        gap_1ms_10s_.mean(), gap_2ms_10s_.mean(), gaps_10s_.mean(),
    };
    if (std::isfinite(details.lattice_excess)) {
        stream.excess_2s.add(stamp, details.lattice_excess);
        stream.excess_10s.add(stamp, details.lattice_excess);
        all_excess_2s_.add(stamp, details.lattice_excess);
        all_excess_10s_.add(stamp, details.lattice_excess);
    }
    if (std::isfinite(details.lattice_spread)) stream.spread_10s.add(stamp, details.lattice_spread);
    stream.locked_10s.add(stamp, details.mode > 0 ? 1.0 : 0.0);
    stream.messages_2s.add(stamp, 1.0);
    stream.messages_10s.add(stamp, 1.0);
    if (std::isfinite(interval_any) && interval_any >= 0.0 && interval_any < 0.05) {
        const double gap_ms = std::round(interval_any * 1000.0);
        gaps_10s_.add(stamp, interval_any);
        burst_10s_.add(stamp, gap_ms == 0.0 ? 1.0 : 0.0);
        gap_1ms_10s_.add(stamp, gap_ms == 1.0 ? 1.0 : 0.0);
        gap_2ms_10s_.add(stamp, gap_ms == 2.0 ? 1.0 : 0.0);
    }
    sequences_10s_.emplace_back(stamp, metadata.sequence);

    const double pred_mean = prediction.delay ? prediction.delay->mean() : kNan;
    const double pred_std = prediction.delay ? prediction.delay->standardDeviation() : kNan;
    std::vector<double> features = {
        static_cast<double>(details.channel), static_cast<double>(details.mode), details.excess,
        details.lattice_excess, details.lattice_spread, static_cast<double>(details.lattice_samples),
        static_cast<double>(details.chain_samples), details.prior_median, details.prior_std, pred_mean, pred_std,
        metadata.new_content ? 1.0 : 0.0,
        interval, interval_error, excess_mean_10, excess_std_10, excess_mean_50,
        excess_count ? excess_sum / excess_count : kNan, excess_max, static_cast<double>(excess_count),
        static_cast<double>(count_10), static_cast<double>(count_50), count_200, sequence_gap, sequence_rate,
        interval_any, static_cast<double>(same_stamp_),
    };
    features.insert(features.end(), long_window.begin(), long_window.end());
    return features;
}

} // namespace crawler_estimator
