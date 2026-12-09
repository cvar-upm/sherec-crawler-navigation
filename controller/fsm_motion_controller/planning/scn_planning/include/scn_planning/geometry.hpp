// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "scn_planning/coverage_lanes.hpp"
#include <optional>
#include <vector>

namespace scn_planning::geometry {

struct Bounds {
  double min;
  double max;
};

Point2D add(Point2D a, Point2D b);
Point2D subtract(Point2D a, Point2D b);
Point2D scale(Point2D p, double s);
double dot(Point2D a, Point2D b);
double cross(Point2D a, Point2D b);
double norm(Point2D p);

// Removes adjacent duplicate vertices and optional closing vertex, translates
// into a local frame, validates ordered convexity and nonzero area.
bool normalize_convex(const std::vector<Point2D>& input, double tolerance,
                      Point2D& origin, std::vector<Point2D>& local);

Bounds projection_bounds(const std::vector<Point2D>& polygon, Point2D direction);

// Polygon expressed as (longitudinal, transverse) coordinates. Returns extrema
// of the intersection of the polygon with the closed strip lo <= y <= hi.
std::optional<Bounds> strip_bounds(const std::vector<Point2D>& polygon,
                                   double lo, double hi);

} // namespace scn_planning::geometry
