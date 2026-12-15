// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>

namespace crawler_estimator
{

// One delay hypothesis: delay = gateway stamp - sampling time.
struct DelayHypothesis
{
    double delay{0.0};        // [s]
    double probability{0.0};
};

// Discrete delay PDF: non-negative finite delays, equal delays merged, probabilities summing to 1.
class DiscreteDelayDistribution
{
public:
    // Throws on negative or non-finite values, or no probability mass.
    explicit DiscreteDelayDistribution(std::vector<DelayHypothesis> hypotheses);
    static DiscreteDelayDistribution delta(double delay);

    // Ascending delays.
    const std::vector<DelayHypothesis>& hypotheses() const { return hypotheses_; }
    double mean() const;
    double standardDeviation() const;
    // Smallest delay with P(delay <= d) >= p.
    double quantile(double p) const;
    // Continuous ranked probability score of a true delay: E|D - d| - E|D - D'| / 2 [s], 0 = exact.
    double crps(double delay) const;
    // P(D < d) + P(D = d) / 2: uniform over many true delays when calibrated (PIT).
    double cdf(double delay) const;
    // P(|D - d| <= width / 2): the probability of the true delay at this resolution.
    double probabilityNear(double delay, double width) const;

    // Mismatch studies: delays mean + spread (delay - mean) + shift, clamped at 0.
    DiscreteDelayDistribution transformed(double shift, double spread) const;
    // Without the hypotheses below min_probability (the largest is kept).
    DiscreteDelayDistribution pruned(double min_probability) const;

private:
    std::vector<DelayHypothesis> hypotheses_;
};

} // namespace crawler_estimator
