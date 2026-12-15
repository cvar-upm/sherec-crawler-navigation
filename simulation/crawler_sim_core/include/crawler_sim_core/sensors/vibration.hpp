// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>
#include <random>

#include "crawler_sim_core/types.hpp"

namespace crawler_sim
{

/// Structural vibration of the body while the tracks run. It is a real acceleration of the
/// sensor boards, so every accelerometer sees it (IMU accelerometer, inclinometer); it does
/// not enter the rigid-body physics or the ground truth.
///
/// Each body axis is an Ornstein-Uhlenbeck process (first-order coloured noise) with
/// correlation time `tau`, scaled by sigma = axis_scale * gain * |v_track|^exponent, where
/// v_track is the mean absolute belt speed of the two tracks. The discretisation is exact for
/// any time step, so the event engine can query it at arbitrary (non-decreasing) times; two
/// queries at the same time return the same vibration.
class VibrationSource
{
public:
  struct Params
  {
    bool enabled{false};
    double gain{0.0};                 ///< [(m/s^2)/(m/s)^exponent]
    double exponent{1.0};
    Vec3 axis_scale{Vec3::Ones()};    ///< body x, y, z
    double tau{3e-3};                 ///< correlation time [s]
  };

  VibrationSource() = default;
  VibrationSource(const Params& p, Rng rng) : p_(p), rng_(std::move(rng)) {}

  /// Vibration acceleration in the body frame at time t [m/s^2].
  Vec3 sample(double t, double track_speed)
  {
    if (!p_.enabled) {
      return Vec3::Zero();
    }
    std::normal_distribution<double> n(0.0, 1.0);
    if (!init_) {
      x_ = Vec3(n(rng_), n(rng_), n(rng_));  // stationary start: unit variance
      init_ = true;
    } else if (t > last_t_) {
      const double phi = std::exp(-(t - last_t_) / p_.tau);
      const double q = std::sqrt(1.0 - phi * phi);
      for (int i = 0; i < 3; ++i) {
        x_[i] = phi * x_[i] + q * n(rng_);
      }
    }
    last_t_ = std::max(last_t_, t);
    const double sigma = p_.gain * std::pow(std::abs(track_speed), p_.exponent);
    return sigma * p_.axis_scale.cwiseProduct(x_);
  }

  const Params& params() const { return p_; }

private:
  Params p_;
  Rng rng_;
  Vec3 x_{Vec3::Zero()};  ///< unit-variance state
  double last_t_{0.0};
  bool init_{false};
};

}  // namespace crawler_sim
