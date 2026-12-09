// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "test_support.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace scn_planning::test {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
void near(double actual, double expected, double tolerance) {
  if (!(std::abs(actual - expected) <= tolerance))
    throw std::runtime_error("Expected " + std::to_string(expected) +
                             ", got " + std::to_string(actual));
}
std::vector<Point2D> rectangle(double length, double width) {
  return {{0, 0}, {length, 0}, {length, width}, {0, width}};
}
std::vector<Point2D> transform(const std::vector<Point2D>& points, double a,
                               Point2D t) {
  std::vector<Point2D> out;
  for (const auto& p : points)
    out.push_back({std::cos(a)*p.x - std::sin(a)*p.y + t.x,
                   std::sin(a)*p.x + std::cos(a)*p.y + t.y});
  return out;
}
void check_coverage(const std::vector<Point2D>& polygon,
                    const std::vector<Lane>& lanes, double tool_width,
                    double tolerance) {
  require(!lanes.empty(), "empty plan");
  const auto covered = [&](Point2D p) {
    for (const auto& lane : lanes) {
      const double dx = lane.end.x - lane.start.x;
      const double dy = lane.end.y - lane.start.y;
      const double l = std::hypot(dx, dy);
      require(l > 0.0, "degenerate lane");
      const double x = p.x - lane.start.x;
      const double y = p.y - lane.start.y;
      const double along = (x*dx + y*dy)/l;
      const double lateral = (y*dx - x*dy)/l;
      if (along >= -tolerance && along <= l + tolerance &&
          std::abs(lateral) <= tool_width/2 + tolerance) return true;
    }
    return false;
  };
  constexpr int steps = 30;
  for (std::size_t k = 1; k+1 < polygon.size(); ++k) {
    const auto a = polygon[0];
    const auto b = polygon[k];
    const auto c = polygon[k+1];
    for (int i = 0; i <= steps; ++i) {
      for (int j = 0; j <= steps-i; ++j) {
        const double s = static_cast<double>(i)/steps;
        const double t = static_cast<double>(j)/steps;
        require(covered({a.x+s*(b.x-a.x)+t*(c.x-a.x),
                         a.y+s*(b.y-a.y)+t*(c.y-a.y)}),
                "uncovered sample in convex polygon");
      }
    }
  }
}
}
