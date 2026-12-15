// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <random>

#include "crawler_sim_core/dynamics/physics.hpp"

namespace crawler_sim
{

/// Per-axis error model: white noise, constant bias plus random walk, quantisation, saturation.
struct NoiseParams
{
  double noise_std{0.0};
  double bias_std{0.0};      ///< std of the initial bias (drawn once per run)
  double bias_walk{0.0};     ///< bias random walk [unit / sqrt(s)]
  double resolution{0.0};    ///< LSB; 0 = no quantisation
  double range{0.0};         ///< saturation |value| <= range; 0 = unlimited
};

class NoiseChannel
{
public:
  NoiseChannel() = default;
  NoiseChannel(const NoiseParams& p, Rng& rng) : p_(p)
  {
    if (p_.bias_std > 0.0) {
      bias_ = std::normal_distribution<double>(0.0, p_.bias_std)(rng);
    }
  }

  double apply(double truth, double t, Rng& rng)
  {
    if (p_.bias_walk > 0.0 && t > last_t_) {
      bias_ += std::normal_distribution<double>(0.0, p_.bias_walk * std::sqrt(t - last_t_))(rng);
    }
    last_t_ = t;
    double y = truth + bias_;
    if (p_.noise_std > 0.0) {
      y += std::normal_distribution<double>(0.0, p_.noise_std)(rng);
    }
    if (p_.range > 0.0) {
      y = std::clamp(y, -p_.range, p_.range);
    }
    if (p_.resolution > 0.0) {
      y = std::round(y / p_.resolution) * p_.resolution;
    }
    return y;
  }

private:
  NoiseParams p_;
  double bias_{0.0};
  double last_t_{0.0};
};

/// Rigid mounting of a sensor on base_link.
struct Mounting
{
  Vec3 position{Vec3::Zero()};
  Mat3 R_BS{Mat3::Identity()};  ///< sensor frame -> body frame
};

/// Gyroscope truth: angular velocity of the body expressed in the sensor frame.
inline Vec3 gyroTruth(const TruthSnapshot& s, const Mounting& m)
{
  return m.R_BS.transpose() * Vec3(0.0, 0.0, s.r);
}

/// Accelerometer truth: specific force f = a - g at the mounting point, sensor frame.
inline Vec3 accelTruth(const TruthSnapshot& s, const Mounting& m)
{
  const Vec3& p = m.position;
  const double r = s.r;
  const double rd = s.yaw_accel;
  const Vec3 a_p(s.accel_body.x() - rd * p.y() - r * r * p.x(),
                 s.accel_body.y() + rd * p.x() - r * r * p.y(), 0.0);
  return m.R_BS.transpose() * (a_p - s.gravity_body);
}

/// Inclinometer angles of a specific-force vector as the SCL3300 defines them: the angle of
/// each sensor axis to the horizontal plane, angle_i = asin(f_i / |f|). Their sines form the unit
/// direction of f, so unlike roll/pitch none of them is singular. Static case: angle_x > 0 when
/// the x axis points up.
inline Vec3 anglesFromSpecificForce(const Vec3& f)
{
  const double n = f.norm();
  if (!(n > 0.0)) {
    return Vec3::Zero();
  }
  return Vec3(std::asin(std::clamp(f.x() / n, -1.0, 1.0)), std::asin(std::clamp(f.y() / n, -1.0, 1.0)),
              std::asin(std::clamp(f.z() / n, -1.0, 1.0)));
}

/// Accelerometer-based inclinometer (SCL3300-like) with an internal first-order low-pass filter.
/// Because of the filter, "the sampling time" of its output is not a single instant; the group
/// delay of the filter is part of the timing problem.
///
/// Both outputs of a sample, the three angles and the acceleration, are computed from the same
/// filtered, noisy specific force (the recordings show them 80-85 % correlated, with the same
/// direction noise of ~0.4 mrad).
class InclinometerModel
{
public:
  struct Params
  {
    Mounting mounting;
    double filter_tau{0.05};            ///< [s], 0 = no filtering
    bool include_linear_accel{true};    ///< MEMS inclinometers also sense linear acceleration
    NoiseParams accel_noise;            ///< per axis on the filtered specific force [m/s^2]
    double scale{1.0};                  ///< acceleration scale factor
    double angle_resolution{0.0};       ///< output LSB of the angles [rad]; 0 = none
    double accel_resolution{0.0};       ///< output LSB of the acceleration [m/s^2]; 0 = none
  };

  struct Output
  {
    Vec3 angles{Vec3::Zero()};  ///< [rad], see anglesFromSpecificForce
    Vec3 accel{Vec3::Zero()};   ///< specific force [m/s^2], sensor frame
  };

  InclinometerModel() = default;
  InclinometerModel(const Params& p, Rng& rng) : p_(p)
  {
    for (auto& n : noise_) {
      n = NoiseChannel(p_.accel_noise, rng);
    }
  }

  /// Internal sample: update the filter with the instantaneous specific force plus the
  /// structural vibration (body frame, see VibrationSource).
  void update(const TruthSnapshot& s, const Vec3& vibration_body = Vec3::Zero())
  {
    const Vec3 f = (p_.include_linear_accel ? accelTruth(s, p_.mounting)
                                            : Vec3(p_.mounting.R_BS.transpose() * (-s.gravity_body))) +
                   p_.mounting.R_BS.transpose() * vibration_body;
    if (!init_ || p_.filter_tau <= 0.0) {
      filtered_ = f;
      init_ = true;
    } else {
      const double a = 1.0 - std::exp(-(s.t - last_t_) / p_.filter_tau);
      filtered_ += a * (f - filtered_);
    }
    last_t_ = s.t;
  }

  /// Noise-free static angles at the current instant (reference for evaluation).
  Vec3 truth(const TruthSnapshot& s) const
  {
    return anglesFromSpecificForce(p_.mounting.R_BS.transpose() * (-s.gravity_body));
  }

  Output measure(double t, Rng& rng)
  {
    Vec3 f;
    for (int i = 0; i < 3; ++i) {
      f[i] = noise_[i].apply(p_.scale * filtered_[i], t, rng);
    }
    return Output{quantize(anglesFromSpecificForce(f), p_.angle_resolution), quantize(f, p_.accel_resolution)};
  }

private:
  static Vec3 quantize(const Vec3& v, double lsb)
  {
    if (!(lsb > 0.0)) {
      return v;
    }
    return ((v / lsb).array().round() * lsb).matrix() + Vec3::Zero();  // + 0: no "-0"
  }

  Params p_;
  std::array<NoiseChannel, 3> noise_;
  Vec3 filtered_{Vec3::Zero()};
  double last_t_{0.0};
  bool init_{false};
};

/// Incremental motor-shaft encoder plus the driver's speed estimate (count difference
/// over a sliding window, so the speed lags the true speed by about half the window). The
/// estimate may be updated on its own cycle and held in between, so a reading also lags by
/// the time since the last update.
class EncoderModel
{
public:
  struct Params
  {
    double counts_per_rev{4096.0};  ///< after quadrature decoding
    int velocity_window{10};        ///< samples used for the speed estimate
    double velocity_period{0.0};    ///< [s] update period of the speed estimate; 0 = every sample
    double velocity_phase{-1.0};    ///< [s] first update after the first sample; < 0 = random in [0, period)
    double velocity_drift_ppm{0.0}; ///< update period error against the sample clock
    double rpm_resolution{1.0};
    double temperature{40.0};       ///< [degC]
    double temperature_noise{0.2};
    double temperature_resolution{1.0};
    bool invert{false};             ///< mirrored mounting (e.g. right motor)
  };

  struct Reading
  {
    int64_t counts{0};
    double rpm{0.0};
    double temperature{0.0};
  };

  EncoderModel() = default;
  explicit EncoderModel(const Params& p) : p_(p) {}

  Reading sample(double t, double shaft_angle, Rng& rng)
  {
    const double sign = p_.invert ? -1.0 : 1.0;
    Reading r;
    r.counts = static_cast<int64_t>(std::floor(sign * shaft_angle * p_.counts_per_rev / (2.0 * kPi)));
    history_.emplace_back(t, r.counts);
    while (static_cast<int>(history_.size()) > p_.velocity_window + 1) {
      history_.pop_front();
    }
    bool update = true;
    if (p_.velocity_period > 0.0) {
      if (!std::isfinite(next_update_)) {
        const double phase = p_.velocity_phase >= 0.0
                                 ? p_.velocity_phase
                                 : std::uniform_real_distribution<double>(0.0, p_.velocity_period)(rng);
        next_update_ = t + phase;
      }
      update = t >= next_update_;
      if (update) next_update_ += p_.velocity_period * (1.0 + 1e-6 * p_.velocity_drift_ppm);
    }
    if (update && history_.size() >= 2) {
      const double dt = history_.back().first - history_.front().first;
      const double dc = static_cast<double>(history_.back().second - history_.front().second);
      rpm_ = dc / p_.counts_per_rev / dt * 60.0;
      if (p_.rpm_resolution > 0.0) {
        rpm_ = std::round(rpm_ / p_.rpm_resolution) * p_.rpm_resolution + 0.0;  // + 0.0: no "-0"
      }
    }
    r.rpm = rpm_;
    double temp = p_.temperature;
    if (p_.temperature_noise > 0.0) {  // a normal distribution needs std > 0
      temp += std::normal_distribution<double>(0.0, p_.temperature_noise)(rng);
    }
    if (p_.temperature_resolution > 0.0) {
      temp = std::round(temp / p_.temperature_resolution) * p_.temperature_resolution;
    }
    r.temperature = temp;
    return r;
  }

  const Params& params() const { return p_; }

private:
  Params p_;
  std::deque<std::pair<double, int64_t>> history_;
  double rpm_{0.0};  ///< latest speed estimate
  double next_update_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace crawler_sim
