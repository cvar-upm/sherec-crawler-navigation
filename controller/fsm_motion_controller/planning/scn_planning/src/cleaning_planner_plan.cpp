// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "cleaning_planner_block.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace scn_planning {

using Lanes = scn_msgs::msg::CoverageLanesResult;
using Mission = scn_msgs::msg::CrawlerMission;
using Target = scn_msgs::msg::CrawlerTarget;

void plan(const Lanes& lanes, const CleaningOptions& options, Mission& mission) {
  mission.targets.clear();
  mission.request_id = lanes.request_id;
  mission.header = lanes.header;
  const auto n = lanes.lanes.size();
  if (lanes.status != Lanes::SUCCESS || n == 0) return;

  const auto lane_at = [&](std::size_t i) -> const auto& {
    return lanes.lanes[options.reverse_order ? n - 1 - i : i];
  };
  const auto start = [&](std::size_t i) -> const auto& {
    const auto& lane = lane_at(i);
    return options.reverse_direction ? lane.end : lane.start;
  };
  const auto end = [&](std::size_t i) -> const auto& {
    const auto& lane = lane_at(i);
    return options.reverse_direction ? lane.start : lane.end;
  };
  const double dx = end(0).x - start(0).x;
  const double dy = end(0).y - start(0).y;
  const double length = std::hypot(dx, dy);
  if (!(length > 0.0) || !std::isfinite(length))
    throw std::invalid_argument("Invalid coverage lane");
  const double ux = dx / length, uy = dy / length;
  const auto offset = [&](const auto& point, double distance) {
    auto p = point;
    p.x += distance * ux;
    p.y += distance * uy;
    return p;
  };
  const auto add = [&](const auto& point, std::uint8_t maneuver, bool backward,
                       std::uint8_t tool_state) {
    auto& target = mission.targets.emplace_back();
    target.pose.position = point;
    target.pose.orientation.w = 1.0;
    target.maneuver = maneuver;
    target.backward = backward;
    target.tool_state = tool_state;
  };
  // Five targets per lane, plus the final return STOP.
  if (n > (mission.targets.max_size() - 1) / 5)
    throw std::length_error("Too many coverage lanes");
  mission.targets.reserve(5 * n + 1);
  for (std::size_t i = 0; i < n; ++i) {
    const auto& a = start(i);
    const auto& b = end(i);
    double entry = options.entry_distance;
    if (i != 0) {
      // The return must have a negative longitudinal component even if the
      // next lane starts far ahead of the preceding lane's end. Extend the
      // approach as needed; the configured entry distance is a minimum.
      const auto& prev_end = end(i - 1);
      const double advance = (a.x - prev_end.x) * ux + (a.y - prev_end.y) * uy;
      entry = std::max(entry, advance - options.exit_distance + options.entry_distance);
    }
    add(offset(a, -entry), 0, false, 0);
    add(offset(a, -entry + options.alignment_distance), Target::PASS, false, 0);
    add(a, Target::PASS, false, Target::CLEANING);
    add(b, Target::PASS, false, 0);
    add(offset(b, options.exit_distance), 0, true, 0);
  }
  add(offset(start(n - 1), -options.entry_distance), 0, false, 0);
}

} // namespace scn_planning
