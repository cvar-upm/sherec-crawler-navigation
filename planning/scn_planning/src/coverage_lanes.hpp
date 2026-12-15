// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <vector>

namespace scn_planning {

struct Point2D {
  double x{};
  double y{};
};

struct Lane {
  Point2D start;
  Point2D end;
};

enum class Optimization { MinLanes, FixedHeading };
enum class Status { Success, InvalidPolygon, InvalidWorkingWidth, PlanningError };

struct CoverageOptions {
  Optimization optimization{Optimization::MinLanes};
  double overlap{0.0};
  double fixed_heading{0.0}; // radians, modulo pi
  double geometry_tolerance{1e-8}; // metres
  std::size_t max_vertices{1024};
  std::size_t max_lanes{10000};
};

struct CoverageResult {
  Status status{Status::PlanningError};
  std::vector<Lane> lanes;
};

bool valid_options(const CoverageOptions& options) noexcept;

// Closed or open, CW or CCW polygon. Input is never convexified.
// Each lane covers the longitudinal extent of its assigned transverse strip.
CoverageResult generate_coverage_lanes(const std::vector<Point2D>& polygon,
                                       double working_width,
                                       const CoverageOptions& options = {});

} // namespace scn_planning
