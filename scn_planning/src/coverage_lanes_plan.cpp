// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_planning/coverage_lanes.hpp"
#include <scn_msgs/msg/coverage_request.hpp>
#include <scn_msgs/msg/coverage_lanes_result.hpp>
#include <cmath>
#include <cstdint>

namespace scn_planning {
namespace {
using Request = scn_msgs::msg::CoverageRequest;
using Result = scn_msgs::msg::CoverageLanesResult;

std::uint8_t wire_status(Status status) {
  switch (status) {
    case Status::Success: return Result::SUCCESS;
    case Status::InvalidPolygon: return Result::INVALID_POLYGON;
    case Status::InvalidWorkingWidth: return Result::INVALID_WORKING_WIDTH;
    default: return Result::PLANNING_ERROR;
  }
}

} // namespace

void plan(const Request& request, const CoverageOptions& options, Result& result) {
  result.status = Result::PLANNING_ERROR;
  result.lanes.clear();
  result.request_id = request.request_id;
  result.header = request.header;
  const auto& points = request.area.points;
  if (points.empty()) {
    result.status = Result::INVALID_POLYGON;
    return;
  }
  if (points.size() > options.max_vertices) return;
  const double z = points.front().z;
  if (!std::isfinite(z)) {
    result.status = Result::INVALID_POLYGON;
    return;
  }
  std::vector<Point2D> polygon;
  polygon.reserve(points.size());
  for (const auto& point : points) {
    if (!std::isfinite(point.z) || std::abs(point.z - z) > options.geometry_tolerance) {
      result.status = Result::INVALID_POLYGON;
      return;
    }
    polygon.push_back({point.x, point.y});
  }
  auto coverage = generate_coverage_lanes(polygon, request.working_width, options);
  if (coverage.status != Status::Success) {
    result.status = wire_status(coverage.status);
    return;
  }
  result.lanes.reserve(coverage.lanes.size());
  for (const auto& lane : coverage.lanes) {
    auto& out = result.lanes.emplace_back();
    out.start.x = lane.start.x;
    out.start.y = lane.start.y;
    out.start.z = z;
    out.end.x = lane.end.x;
    out.end.y = lane.end.y;
    out.end.z = z;
  }
  result.status = Result::SUCCESS;
}
} // namespace scn_planning
