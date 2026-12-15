// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/discrete_delay_distribution.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace crawler_estimator
{

namespace
{

constexpr double kDelayTolerance = 1.0e-9;  // [s] equal delays

} // namespace

DiscreteDelayDistribution::DiscreteDelayDistribution(std::vector<DelayHypothesis> hypotheses)
{
    for (const DelayHypothesis& hypothesis : hypotheses) {
        if (!std::isfinite(hypothesis.delay) || hypothesis.delay < 0.0 || !std::isfinite(hypothesis.probability) ||
            hypothesis.probability < 0.0) {
            throw std::invalid_argument("delay distribution: delays and probabilities must be finite and >= 0");
        }
    }
    std::sort(hypotheses.begin(), hypotheses.end(),
              [](const DelayHypothesis& lhs, const DelayHypothesis& rhs) { return lhs.delay < rhs.delay; });

    double total = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses) {
        if (hypothesis.probability == 0.0) continue;
        if (!hypotheses_.empty() && hypothesis.delay - hypotheses_.back().delay < kDelayTolerance) {
            hypotheses_.back().probability += hypothesis.probability;
        } else {
            hypotheses_.push_back(hypothesis);
        }
        total += hypothesis.probability;
    }
    if (hypotheses_.empty()) throw std::invalid_argument("delay distribution: no probability mass");
    for (DelayHypothesis& hypothesis : hypotheses_) hypothesis.probability /= total;
}

DiscreteDelayDistribution DiscreteDelayDistribution::delta(double delay)
{
    return DiscreteDelayDistribution({{delay, 1.0}});
}

double DiscreteDelayDistribution::mean() const
{
    double mean = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses_) mean += hypothesis.probability * hypothesis.delay;
    return mean;
}

double DiscreteDelayDistribution::standardDeviation() const
{
    const double m = mean();
    double variance = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses_) {
        variance += hypothesis.probability * (hypothesis.delay - m) * (hypothesis.delay - m);
    }
    return std::sqrt(variance);
}

double DiscreteDelayDistribution::quantile(double p) const
{
    double cumulative = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses_) {
        cumulative += hypothesis.probability;
        if (cumulative >= p - 1e-12) return hypothesis.delay;
    }
    return hypotheses_.back().delay;
}

double DiscreteDelayDistribution::crps(double delay) const
{
    double to_truth = 0.0;
    double spread = 0.0;
    for (const DelayHypothesis& a : hypotheses_) {
        to_truth += a.probability * std::abs(a.delay - delay);
        for (const DelayHypothesis& b : hypotheses_) spread += a.probability * b.probability * std::abs(a.delay - b.delay);
    }
    return to_truth - 0.5 * spread;
}

double DiscreteDelayDistribution::cdf(double delay) const
{
    double below = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses_) {
        if (std::abs(hypothesis.delay - delay) < kDelayTolerance) below += 0.5 * hypothesis.probability;
        else if (hypothesis.delay < delay) below += hypothesis.probability;
    }
    return below;
}

double DiscreteDelayDistribution::probabilityNear(double delay, double width) const
{
    double near = 0.0;
    for (const DelayHypothesis& hypothesis : hypotheses_) {
        if (std::abs(hypothesis.delay - delay) <= 0.5 * width + kDelayTolerance) near += hypothesis.probability;
    }
    return near;
}

DiscreteDelayDistribution DiscreteDelayDistribution::transformed(double shift, double spread) const
{
    if (!std::isfinite(shift) || !std::isfinite(spread) || spread < 0.0) {
        throw std::invalid_argument("delay distribution: shift must be finite and spread >= 0");
    }
    const double m = mean();
    std::vector<DelayHypothesis> hypotheses = hypotheses_;
    for (DelayHypothesis& hypothesis : hypotheses) {
        hypothesis.delay = std::max(0.0, m + spread * (hypothesis.delay - m) + shift);
    }
    return DiscreteDelayDistribution(std::move(hypotheses));
}

DiscreteDelayDistribution DiscreteDelayDistribution::pruned(double min_probability) const
{
    const auto largest = std::max_element(
        hypotheses_.begin(), hypotheses_.end(),
        [](const DelayHypothesis& lhs, const DelayHypothesis& rhs) { return lhs.probability < rhs.probability; });
    std::vector<DelayHypothesis> hypotheses;
    for (auto it = hypotheses_.begin(); it != hypotheses_.end(); ++it) {
        if (it == largest || it->probability >= min_probability) hypotheses.push_back(*it);
    }
    return DiscreteDelayDistribution(std::move(hypotheses));
}

} // namespace crawler_estimator
