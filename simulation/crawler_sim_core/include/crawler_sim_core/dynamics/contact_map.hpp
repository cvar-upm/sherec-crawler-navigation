// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "crawler_sim_core/dynamics/params.hpp"

namespace crawler_sim
{

/// Local contact conditions at a point of the hull.
struct ContactProperties
{
  double mu_static{0.7};
  double mu_kinetic{0.5};
  double adhesion_scale{1.0};  ///< multiplies the robot's nominal magnetic adhesion
};

/// Region of the hull with different contact properties (wet paint, weld seam, thick coating...).
struct ContactPatch
{
  enum class Shape { kRect, kCircle };

  std::string name;
  Shape shape{Shape::kRect};
  Vec2 center{Vec2::Zero()};
  Vec2 size{Vec2::Ones()};  ///< full extents for rectangles; size.x() is the radius for circles
  double edge{0.0};         ///< [m] width of the linear transition centred on the boundary; 0 = sharp
  ContactProperties props;

  bool contains(const Vec2& p) const { return weight(p) > 0.0; }

  /// 1 inside, 0 outside, linear across the edge.
  double weight(const Vec2& p) const
  {
    const Vec2 d = p - center;
    const double inside = shape == Shape::kCircle
                              ? size.x() - d.norm()
                              : std::min(0.5 * size.x() - std::abs(d.x()), 0.5 * size.y() - std::abs(d.y()));
    if (edge <= 0.0) return inside >= 0.0 ? 1.0 : 0.0;
    return std::clamp(0.5 + inside / edge, 0.0, 1.0);
  }
};

/// Spatial map of contact conditions plus global scales that scenarios change over time.
class ContactMap
{
public:
  ContactMap() = default;
  explicit ContactMap(const ContactProperties& base) : base_(base) {}

  /// Later patches are blended over earlier ones by their weight (inside: the last one wins).
  ContactProperties at(const Vec2& hull_xy) const
  {
    ContactProperties p = base_;
    for (const auto& patch : patches_) {
      const double w = patch.weight(hull_xy);
      if (w <= 0.0) continue;
      p.mu_static += w * (patch.props.mu_static - p.mu_static);
      p.mu_kinetic += w * (patch.props.mu_kinetic - p.mu_kinetic);
      p.adhesion_scale += w * (patch.props.adhesion_scale - p.adhesion_scale);
    }
    p.mu_static *= mu_scale_;
    p.mu_kinetic *= mu_scale_;
    p.adhesion_scale *= adhesion_scale_;
    return p;
  }

  std::vector<ContactPatch>& patches() { return patches_; }
  const std::vector<ContactPatch>& patches() const { return patches_; }

  void setMuScale(double s) { mu_scale_ = s; }
  void setAdhesionScale(double s) { adhesion_scale_ = s; }
  double muScale() const { return mu_scale_; }
  double adhesionScale() const { return adhesion_scale_; }

private:
  ContactProperties base_;
  std::vector<ContactPatch> patches_;
  double mu_scale_{1.0};
  double adhesion_scale_{1.0};
};

}  // namespace crawler_sim
