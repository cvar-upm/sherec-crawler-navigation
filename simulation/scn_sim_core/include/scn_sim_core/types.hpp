// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <random>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace crawler_sim
{

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
using Rng = std::mt19937_64;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Track side index. Left is +y in the body frame (REP-103).
enum Side : int { kLeft = 0, kRight = 1 };

inline Mat2 rot2(double a)
{
  Mat2 R;
  R << std::cos(a), -std::sin(a), std::sin(a), std::cos(a);
  return R;
}

inline Mat3 rotZ(double a)
{
  return Eigen::AngleAxisd(a, Vec3::UnitZ()).toRotationMatrix();
}

inline double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

/// Independent, reproducible random stream for one simulation module. Streams are
/// keyed by a fixed id, so enabling or disabling one module never changes the
/// noise realisation of another.
inline Rng makeRng(uint64_t seed, uint64_t stream_id)
{
  std::seed_seq seq{static_cast<uint32_t>(seed), static_cast<uint32_t>(seed >> 32),
                    static_cast<uint32_t>(stream_id), static_cast<uint32_t>(stream_id >> 32)};
  return Rng(seq);
}

}  // namespace crawler_sim
