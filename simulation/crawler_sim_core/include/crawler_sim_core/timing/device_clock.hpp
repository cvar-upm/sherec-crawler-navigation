// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <cmath>

#include "crawler_sim_core/types.hpp"

namespace crawler_sim
{

struct ClockParams
{
  double offset{0.0};      ///< local time at true time 0 [s]
  double drift_ppm{0.0};   ///< oscillator frequency error [ppm]
  double jitter_std{0.0};  ///< per-tick timing jitter (truncated at 3 sigma) [s]
};

/// Free-running device oscillator: local = offset + (1 + drift) * t_true.
class DeviceClock
{
public:
  DeviceClock() = default;
  explicit DeviceClock(const ClockParams& p) : p_(p) {}

  double localTime(double t_true) const { return p_.offset + (1.0 + p_.drift_ppm * 1e-6) * t_true; }
  double trueTime(double t_local) const { return (t_local - p_.offset) / (1.0 + p_.drift_ppm * 1e-6); }

  /// First tick of a local periodic schedule (period, phase) at or after true time t.
  double nextTickAfter(double t_true, double period, double phase = 0.0) const
  {
    if (period <= 0.0) {
      return t_true;
    }
    const double local = localTime(t_true);
    double k = std::ceil((local - phase) / period - 1e-9);
    return trueTime(phase + k * period);
  }

  /// Truncated Gaussian jitter sample.
  double jitter(Rng& rng) const
  {
    if (p_.jitter_std <= 0.0) {
      return 0.0;
    }
    std::normal_distribution<double> n(0.0, p_.jitter_std);
    return std::clamp(n(rng), -3.0 * p_.jitter_std, 3.0 * p_.jitter_std);
  }

  const ClockParams& params() const { return p_; }

private:
  ClockParams p_;
};

/// Periodic sampling instants of a device: tick k happens at local time phase + k*period,
/// mapped to true time and perturbed by jitter. Ticks are computed from k, so no rounding
/// error accumulates over long runs.
class PeriodicSchedule
{
public:
  PeriodicSchedule() = default;
  /// Ticks start at the first local tick at or after true time `t_start`.
  PeriodicSchedule(const DeviceClock& clock, double period, double phase, double t_start = 0.0)
  : clock_(clock), period_(period), phase_(phase)
  {
    const double k0 = std::ceil((clock_.localTime(t_start) - phase_) / period_ - 1e-9);
    k_ = static_cast<uint64_t>(std::max(0.0, k0));
  }

  /// True time of the next tick (monotonic even with jitter).
  double next(Rng& rng)
  {
    const double nominal = clock_.trueTime(phase_ + static_cast<double>(k_) * period_);
    ++k_;
    const double t = std::max(nominal + clock_.jitter(rng), last_ + 1e-9);
    last_ = t;
    return t;
  }

private:
  DeviceClock clock_;
  double period_{1.0};
  double phase_{0.0};
  uint64_t k_{0};
  double last_{-1.0};
};

}  // namespace crawler_sim
