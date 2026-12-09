// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_planning/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace scn_planning::geometry {

Point2D add(Point2D a, Point2D b) { return {a.x + b.x, a.y + b.y}; }
Point2D subtract(Point2D a, Point2D b) { return {a.x - b.x, a.y - b.y}; }
Point2D scale(Point2D p, double s) { return {p.x * s, p.y * s}; }
double dot(Point2D a, Point2D b) { return a.x * b.x + a.y * b.y; }
double cross(Point2D a, Point2D b) { return a.x * b.y - a.y * b.x; }
double norm(Point2D p) { return std::hypot(p.x, p.y); }

bool normalize_convex(const std::vector<Point2D>& input, double tolerance,
                      Point2D& origin, std::vector<Point2D>& local) {
  local.clear();
  if (input.size() < 3) return false;
  origin = input.front();
  for (const auto& p : input) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    auto q = subtract(p, origin);
    if (!std::isfinite(q.x) || !std::isfinite(q.y)) return false;
    if (local.empty() || norm(subtract(q, local.back())) > tolerance)
      local.push_back(q);
  }
  if (local.size() > 1 && norm(subtract(local.front(), local.back())) <= tolerance)
    local.pop_back();
  const auto n = local.size();
  if (n < 3) return false;
  double twice_area = 0.0;
  double perimeter = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const auto a = local[i];
    const auto b = local[(i + 1) % n];
    twice_area += cross(a, b);
    perimeter += norm(subtract(b, a));
    for (std::size_t j = i + 1; j < n; ++j)
      if (norm(subtract(a, local[j])) <= tolerance) return false;
  }
  if (!std::isfinite(twice_area) || !std::isfinite(perimeter) ||
      std::abs(twice_area) <= tolerance * perimeter) return false;
  const double orientation = twice_area > 0.0 ? 1.0 : -1.0;
  // Every edge must be a supporting line. Unlike local turn tests, this also
  // rejects self-intersecting star polygons. Reject collinear backtracking.
  for (std::size_t i = 0; i < n; ++i) {
    const auto a = local[i];
    const auto edge = subtract(local[(i + 1) % n], a);
    const auto next = subtract(local[(i + 2) % n], local[(i + 1) % n]);
    const auto length = norm(edge);
    if (length <= tolerance) return false;
    const auto unit = scale(edge, 1.0 / length);
    for (const auto& p : local) {
      const double distance = orientation * cross(unit, subtract(p, a));
      if (!std::isfinite(distance) || distance < -tolerance) return false;
    }
    if (std::abs(cross(unit, next)) <= tolerance && dot(unit, next) < 0.0)
      return false;
  }
  return true;
}

Bounds projection_bounds(const std::vector<Point2D>& polygon, Point2D direction) {
  Bounds out{std::numeric_limits<double>::infinity(),
             -std::numeric_limits<double>::infinity()};
  for (const auto& p : polygon) {
    const auto v = dot(p, direction);
    out.min = std::min(out.min, v);
    out.max = std::max(out.max, v);
  }
  return out;
}

std::optional<Bounds> strip_bounds(const std::vector<Point2D>& polygon,
                                   double lo, double hi) {
  if (polygon.empty() || !(lo <= hi)) return std::nullopt;
  Bounds out{std::numeric_limits<double>::infinity(),
             -std::numeric_limits<double>::infinity()};
  const auto include = [&out](double x) {
    out.min = std::min(out.min, x);
    out.max = std::max(out.max, x);
  };
  // Vertices of the clipped polygon are original vertices inside the strip
  // or intersections of an original edge with either strip boundary.
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto a = polygon[i];
    const auto b = polygon[(i + 1) % polygon.size()];
    if (lo <= a.y && a.y <= hi) include(a.x);
    if (a.y == b.y) continue;
    for (const auto y : {lo, hi}) {
      if (std::min(a.y, b.y) <= y && y <= std::max(a.y, b.y)) {
        const auto t = (y - a.y) / (b.y - a.y);
        include(std::lerp(a.x, b.x, t));
      }
    }
  }
  if (!std::isfinite(out.min) || !std::isfinite(out.max)) return std::nullopt;
  return out;
}

} // namespace scn_planning::geometry
