// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <deque>
#include <initializer_list>
#include <optional>

#include "crawler_estimator_core/estimator_state.hpp"

namespace crawler_estimator
{

// Samples of one scalar signal by sampling time (slip filter inputs): linear between the samples, held beyond
// them. Keeps the samples within `span` of the latest; late samples are inserted in order.
class TimedSensorHistory
{
public:
    struct Sample
    {
        double stamp;
        double value;
        double variance;  // of the sample's noise, independent between samples
    };
    struct Integral
    {
        double value{0.0};
        double variance{0.0};
    };
    // coefficient * integral over [from, to].
    struct Term
    {
        double from;
        double to;
        double coefficient{1.0};
    };

    explicit TimedSensorHistory(double span = 1.0) : span_(span) {}

    void add(double stamp, double value, double variance);
    bool empty() const { return samples_.empty(); }
    std::size_t size() const { return samples_.size(); }
    double oldest() const { return samples_.front().stamp; }
    double latest() const { return samples_.back().stamp; }
    const std::deque<Sample>& samples() const { return samples_; }

    // Sum of the terms, with the variance from the samples' noise (shared samples correlate the terms);
    // empty without samples.
    std::optional<Integral> integral(std::initializer_list<Term> terms) const;
    // Integral over [from, to]; from > to gives minus the integral over [to, from].
    std::optional<Integral> integral(double from, double to) const;
    // Mean over [to - window, to].
    std::optional<Integral> mean(double to, double window) const;

private:
    double span_;
    std::deque<Sample> samples_;
};

// Estimator states by stamp: the state at a past sampling time, interpolated (yaw wrapped), held beyond the
// kept states. Keeps the states within `span` of the latest.
class StateHistory
{
public:
    explicit StateHistory(double span = 1.0) : span_(span) {}

    // Replaces a state of the same stamp; ignores older ones.
    void add(const PlanarHullState& state);
    bool empty() const { return states_.empty(); }
    std::size_t size() const { return states_.size(); }
    // Empty history: zero.
    StateVector at(double stamp) const;

private:
    struct Entry
    {
        double stamp;
        StateVector mean;
    };
    double span_;
    std::deque<Entry> states_;
};

} // namespace crawler_estimator
