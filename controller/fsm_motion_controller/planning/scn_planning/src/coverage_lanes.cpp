// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_planning/coverage_lanes.hpp"
#include "scn_planning/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>

namespace scn_planning {
namespace {
using namespace geometry;

constexpr auto pi = std::numbers::pi_v<double>;

// Canonical reference heading in [0, pi); a geometric line has no direction.
double canonical_heading(double theta) {
  auto a = std::fmod(theta, pi);
  if (a < 0.0) a += pi;
  return a >= pi ? 0.0 : a;
}
Point2D direction(double angle) { return {std::cos(angle), std::sin(angle)}; }
Point2D normal(Point2D u) { return {-u.y, u.x}; }

} // namespace

bool valid_options(const CoverageOptions& o) noexcept {
  return (o.optimization == Optimization::MinLanes ||
          o.optimization == Optimization::FixedHeading) &&
         std::isfinite(o.overlap) && o.overlap >= 0.0 && o.overlap < 1.0 &&
         std::isfinite(o.fixed_heading) && std::isfinite(o.geometry_tolerance) &&
         o.geometry_tolerance > 0.0 && o.max_vertices >= 3 && o.max_lanes > 0;
}

CoverageResult generate_coverage_lanes(const std::vector<Point2D>& polygon,
                                       double working_width, const CoverageOptions& o) {
  if (!valid_options(o)) return {Status::PlanningError, {}};
  const double effective = working_width * (1.0 - o.overlap);
  if (!std::isfinite(working_width) || !std::isfinite(effective) || effective <= 0.0)
    return {Status::InvalidWorkingWidth, {}};
  if (polygon.size() > o.max_vertices) return {Status::PlanningError, {}};
  Point2D origin;
  std::vector<Point2D> local;
  if (!normalize_convex(polygon, o.geometry_tolerance, origin, local))
    return {Status::InvalidPolygon, {}};

  double angle = canonical_heading(o.fixed_heading);
  if (o.optimization == Optimization::MinLanes) {
    // Minimum transverse width of a convex polygon occurs at an edge heading.
    // Minimizing width also minimizes ceil(width / effective_width).
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < local.size(); ++i) {
      const auto edge = subtract(local[(i + 1) % local.size()], local[i]);
      const auto candidate = canonical_heading(std::atan2(edge.y, edge.x));
      const auto bounds = projection_bounds(local, normal(direction(candidate)));
      const auto width = bounds.max - bounds.min;
      if (width < best || (width == best && candidate < angle)) {
        best = width;
        angle = candidate;
      }
    }
  }
  const auto u = direction(angle);
  const auto v = normal(u);
  const auto transverse = projection_bounds(local, v);
  const auto width = transverse.max - transverse.min;
  // Avoid a spurious extra lane when the quotient is an integer to within
  // floating-point roundoff. No geometrical tolerance is used to relax spacing.
  auto ratio = width / effective;
  if (!std::isfinite(ratio) || width <= 0.0 || ratio <= 0.0)
    return {Status::PlanningError, {}};
  const double nearest = std::round(ratio);
  if (nearest >= 1.0 && std::abs(ratio - nearest) <=
      8.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, ratio))
    ratio = nearest;
  const double count = std::ceil(ratio);
  // Limit allocations and runtime before converting to an integer.
  if (count > static_cast<double>(o.max_lanes) ||
      count >= static_cast<double>(std::numeric_limits<std::size_t>::max()))
    return {Status::PlanningError, {}};
  const auto n = static_cast<std::size_t>(count);
  const auto spacing = width / static_cast<double>(n);
  if (!(spacing > 0.0)) return {Status::PlanningError, {}};
  std::vector<Point2D> projected;
  projected.reserve(local.size());
  for (const auto& p : local) projected.push_back({dot(p, u), dot(p, v)});
  CoverageResult result{Status::Success, {}};
  result.lanes.reserve(n);
  const auto world = [&](double x, double y) {
    return add(origin, add(scale(u, x), scale(v, y)));
  };
  for (std::size_t i = 0; i < n; ++i) {
    const auto lo = transverse.min + static_cast<double>(i) * spacing;
    const auto hi = i + 1 == n ? transverse.max :
                    transverse.min + static_cast<double>(i + 1) * spacing;
    const auto mid = std::midpoint(lo, hi);
    const auto bounds = strip_bounds(projected, lo, hi);
    if (!bounds || !(hi > lo) || !(bounds->max > bounds->min))
      return {Status::PlanningError, {}};
    const auto start = world(bounds->min, mid);
    const auto end = world(bounds->max, mid);
    if (!std::isfinite(start.x) || !std::isfinite(start.y) ||
        !std::isfinite(end.x) || !std::isfinite(end.y) ||
        norm(subtract(end, start)) == 0.0)
      return {Status::PlanningError, {}};
    result.lanes.push_back({start, end});
  }
  return result;
}

} // namespace scn_planning
