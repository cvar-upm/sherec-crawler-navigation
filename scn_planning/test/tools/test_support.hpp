// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "scn_planning/coverage_lanes.hpp"
#include <vector>

namespace scn_planning::test {
void require(bool condition, const char* message);
void near(double actual, double expected, double tolerance = 1e-8);
std::vector<Point2D> rectangle(double length, double width);
std::vector<Point2D> transform(const std::vector<Point2D>& points, double angle,
                               Point2D translation = {});
// Check the ideal swept rectangles against a dense sampling of all edges
// and all fan triangles of a convex polygon. Independent of strip clipping.
void check_coverage(const std::vector<Point2D>& polygon,
                    const std::vector<Lane>& lanes, double tool_width,
                    double tolerance = 1e-8);
}
