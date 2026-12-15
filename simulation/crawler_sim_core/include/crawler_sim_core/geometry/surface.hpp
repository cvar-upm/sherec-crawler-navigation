// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_sim_core/types.hpp"

namespace crawler_sim
{

/// Hull surface the crawler is constrained to.
///
/// Positions on the surface are given in 2D hull coordinates (x, y). At each point the
/// surface provides a tangent frame T: x and y span the tangent plane and z is the
/// outward normal (pointing away from the hull, towards the robot).
class Surface
{
public:
  virtual ~Surface() = default;

  /// Rotation from the tangent frame at `hull_xy` to the world frame.
  virtual Mat3 tangentRotation(const Vec2& hull_xy) const = 0;

  /// World position of the surface point at `hull_xy`.
  virtual Vec3 pointToWorld(const Vec2& hull_xy) const = 0;
};

/// Flat hull plate with arbitrary orientation relative to gravity.
///
/// R_WH = Rz(heading) * Rx(inclination). With inclination 0 the plate is a floor,
/// 90 deg a vertical wall (hull +y points up), 180 deg a ceiling.
class InclinedPlane : public Surface
{
public:
  InclinedPlane(double inclination_rad, double heading_rad, const Vec3& origin = Vec3::Zero())
  : origin_(origin)
  {
    set(inclination_rad, heading_rad);
  }

  void set(double inclination_rad, double heading_rad)
  {
    inclination_ = inclination_rad;
    heading_ = heading_rad;
    R_WH_ = (Eigen::AngleAxisd(heading_, Vec3::UnitZ()) *
             Eigen::AngleAxisd(inclination_, Vec3::UnitX())).toRotationMatrix();
  }

  Mat3 tangentRotation(const Vec2&) const override { return R_WH_; }

  Vec3 pointToWorld(const Vec2& xy) const override
  {
    return origin_ + R_WH_ * Vec3(xy.x(), xy.y(), 0.0);
  }

  double inclination() const { return inclination_; }
  double heading() const { return heading_; }
  const Vec3& origin() const { return origin_; }
  const Mat3& rotation() const { return R_WH_; }

private:
  Vec3 origin_;
  double inclination_{0.0};
  double heading_{0.0};
  Mat3 R_WH_{Mat3::Identity()};
};

}  // namespace crawler_sim
