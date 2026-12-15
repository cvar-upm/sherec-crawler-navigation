// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/timed_sensor_history.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "crawler_estimator_core/math.hpp"

namespace crawler_estimator
{

void TimedSensorHistory::add(double stamp, double value, double variance)
{
    if (!std::isfinite(stamp) || !std::isfinite(value)) return;
    const auto it = std::upper_bound(samples_.begin(), samples_.end(), stamp,
                                     [](double t, const Sample& sample) { return t < sample.stamp; });
    samples_.insert(it, {stamp, value, variance});
    while (samples_.front().stamp < samples_.back().stamp - span_) samples_.pop_front();
}

std::optional<TimedSensorHistory::Integral> TimedSensorHistory::integral(std::initializer_list<Term> terms) const
{
    if (samples_.empty()) return std::nullopt;
    // Weight of each sample in the sum.
    std::vector<double> weight(samples_.size(), 0.0);
    const std::size_t last = samples_.size() - 1;
    for (const Term& term : terms) {
        const double sign = term.from <= term.to ? term.coefficient : -term.coefficient;
        const double a = std::min(term.from, term.to);
        const double b = std::max(term.from, term.to);
        // Held before the first and after the last sample.
        if (a < samples_.front().stamp) weight[0] += sign * (std::min(b, samples_.front().stamp) - a);
        if (b > samples_.back().stamp) weight[last] += sign * (b - std::max(a, samples_.back().stamp));
        // Linear between the samples.
        for (std::size_t i = 0; i < last; ++i) {
            const double t0 = samples_[i].stamp;
            const double t1 = samples_[i + 1].stamp;
            const double u = std::max(a, t0);
            const double v = std::min(b, t1);
            if (v <= u || t1 <= t0) continue;
            const double toward_next = ((v - t0) * (v - t0) - (u - t0) * (u - t0)) / (2.0 * (t1 - t0));
            weight[i] += sign * (v - u - toward_next);
            weight[i + 1] += sign * toward_next;
        }
    }
    Integral result;
    for (std::size_t i = 0; i < samples_.size(); ++i) {
        result.value += weight[i] * samples_[i].value;
        result.variance += weight[i] * weight[i] * samples_[i].variance;
    }
    return result;
}

std::optional<TimedSensorHistory::Integral> TimedSensorHistory::integral(double from, double to) const
{
    return integral({Term{from, to}});
}

std::optional<TimedSensorHistory::Integral> TimedSensorHistory::mean(double to, double window) const
{
    return integral({Term{to - window, to, 1.0 / window}});
}

void StateHistory::add(const PlanarHullState& state)
{
    if (!std::isfinite(state.stamp)) return;
    if (!states_.empty() && state.stamp <= states_.back().stamp) {
        if (state.stamp == states_.back().stamp) states_.back().mean = state.mean;
        return;
    }
    states_.push_back({state.stamp, state.mean});
    while (states_.front().stamp < states_.back().stamp - span_) states_.pop_front();
}

StateVector StateHistory::at(double stamp) const
{
    if (states_.empty()) return StateVector::Zero();
    if (stamp <= states_.front().stamp) return states_.front().mean;
    if (stamp >= states_.back().stamp) return states_.back().mean;
    const auto next = std::upper_bound(states_.begin(), states_.end(), stamp,
                                       [](double t, const Entry& entry) { return t < entry.stamp; });
    const Entry& b = *next;
    const Entry& a = *(next - 1);
    const double x = (stamp - a.stamp) / (b.stamp - a.stamp);
    StateVector mean = a.mean + x * (b.mean - a.mean);
    mean[kYawHull] = wrapAngle(a.mean[kYawHull] + x * wrapAngle(b.mean[kYawHull] - a.mean[kYawHull]));
    return mean;
}

} // namespace crawler_estimator
