// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_planning/geometry.hpp"
#include "tools/test_support.hpp"
#include "tools/test_entry.hpp"

#include <algorithm>
#include <limits>

using namespace scn_planning;
using namespace scn_planning::geometry;
using namespace scn_planning::test;

namespace {
void run() {
  Point2D origin;
  std::vector<Point2D> local;
  const auto valid = [&](const std::vector<Point2D>& p) {
    return normalize_convex(p, 1e-8, origin, local);
  };
  auto p = rectangle(4, 2);
  require(valid(p), "rectangle rejected");
  std::reverse(p.begin(), p.end());
  p.push_back(p.front());
  require(valid(p) && local.size()==4, "closed CW rectangle rejected");
  require(valid({{0,0},{0,0},{2,0},{4,0},{4,2},{0,2}}), "adjacent duplicates or collinear vertices rejected");
  require(!valid({{0,0},{4,0},{2,1},{4,2},{0,2}}), "concave accepted");
  require(!valid({{0,0},{4,2},{0,2},{4,0}}), "bow tie accepted");
  require(!valid({{0,3},{2,-3},{-3,1},{3,1},{-2,-3}}), "star accepted");
  require(!valid({{0,0},{2,0},{1,0},{4,0},{4,2},{0,2}}), "backtracking accepted");
  require(!valid({{0,0},{1,0},{2,0}}), "collinear accepted");
  require(!valid({{0,0},{1,0},{0,std::numeric_limits<double>::quiet_NaN()}}), "NaN accepted");
  const std::vector<Point2D> triangle{{0,0},{4,0},{0,2}};
  auto b = strip_bounds(triangle, 0.5, 1.0);
  require(b.has_value(), "strip not found");
  near(b->min, 0); near(b->max, 3);
  b = strip_bounds(triangle, 1.0, 2.0);
  require(b.has_value(), "vertex strip not found");
  near(b->min, 0); near(b->max, 2);
  require(!strip_bounds(triangle, 3, 4), "nonintersecting strip found");
}
}
SCN_TEST_ENTRY(Geometry, ValidationAndStripExtrema, run)
