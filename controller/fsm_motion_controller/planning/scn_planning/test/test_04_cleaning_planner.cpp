// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "cleaning_planner_block.hpp"
#include "tools/test_support.hpp"
#include "tools/test_entry.hpp"
#include <cmath>

namespace scn_planning {
void plan(const scn_msgs::msg::CoverageLanesResult&, const CleaningOptions&,
          scn_msgs::msg::CrawlerMission&);
}

using namespace scn_planning;
using namespace scn_planning::test;
using Lanes = scn_msgs::msg::CoverageLanesResult;
using Mission = scn_msgs::msg::CrawlerMission;
using Target = scn_msgs::msg::CrawlerTarget;

namespace {
void run() {
  Lanes lanes;
  lanes.status = Lanes::SUCCESS;
  lanes.request_id = 42;
  lanes.header.frame_id = "map";
  lanes.header.stamp.sec = 12;
  for (int i = 0; i < 2; ++i) {
    auto& lane = lanes.lanes.emplace_back();
    lane.start.x = 0; lane.start.y = i * 0.5; lane.start.z = 1;
    lane.end.x = 4 - i; lane.end.y = lane.start.y; lane.end.z = 1;
  }
  CleaningOptions options;
  Mission mission;
  for (bool direction : {false, true}) {
    for (bool order : {false, true}) {
      options.reverse_direction = direction;
      options.reverse_order = order;
      plan(lanes, options, mission);
      require(mission.request_id == 42 && mission.header.frame_id == "map" &&
              mission.header.stamp.sec == 12, "metadata lost");
      require(mission.targets.size() == 11, "wrong target count");
      const double u = direction ? -1.0 : 1.0;
      for (std::size_t i = 0; i < 2; ++i) {
        const auto& lane = lanes.lanes[order ? 1 - i : i];
        const auto& a = direction ? lane.end : lane.start;
        const auto& b = direction ? lane.start : lane.end;
        const auto k = 5 * i;
        const auto& t = mission.targets;
        require(t[k].maneuver == 0 && !t[k].backward && t[k].tool_state == 0, "entry STOP");
        require(t[k+1].maneuver == Target::PASS && !t[k+1].backward && t[k+1].tool_state == 0, "alignment PASS");
        require(t[k+2].maneuver == Target::PASS && !t[k+2].backward && t[k+2].tool_state == Target::CLEANING, "cleaning start");
        require(t[k+3].maneuver == Target::PASS && !t[k+3].backward && t[k+3].tool_state == 0, "cleaning end");
        require(t[k+4].maneuver == 0 && t[k+4].backward && t[k+4].tool_state == 0, "return STOP");
        near(t[k].pose.position.x, a.x - u * options.entry_distance);
        near(t[k+1].pose.position.x - t[k].pose.position.x, u * options.alignment_distance);
        near(t[k+2].pose.position.x, a.x);
        near(t[k+3].pose.position.x, b.x);
        near(t[k+4].pose.position.x, b.x + u * options.exit_distance);
        require((t[k+5].pose.position.x - t[k+4].pose.position.x) * u < 0, "return direction");
        for (std::size_t j = k; j < k + 5; ++j) {
          near(t[j].pose.position.y, a.y);
          near(t[j].pose.position.z, 1);
          near(t[j].pose.orientation.w, 1);
        }
      }
      const auto& last = mission.targets.back();
      require(last.maneuver == 0 && !last.backward && last.tool_state == 0, "final STOP");
      near(last.pose.position.y, mission.targets[5].pose.position.y);
      near(last.pose.position.x, mission.targets[5].pose.position.x);
    }
  }
  options = CleaningOptions{};
  // Disjoint longitudinal projections: extend entry to avoid an inverted return.
  lanes.lanes[1].start.x = 10;
  lanes.lanes[1].end.x = 11;
  plan(lanes, options, mission);
  near(mission.targets[4].pose.position.x - mission.targets[5].pose.position.x, options.entry_distance);
  near(mission.targets[7].pose.position.x, 10);
  lanes.lanes.resize(1);
  plan(lanes, options, mission);
  require(mission.targets.size() == 6, "single lane or stale targets");
  near(mission.targets.back().pose.position.x, -options.entry_distance);
  // Verify a real, rotated convex-polygon result from the geometric core.
  const auto polygon = transform({{0, 0}, {4, 0}, {3, 2}, {0, 2}}, 0.63, {10, -5});
  const auto coverage = generate_coverage_lanes(polygon, 0.5);
  require(coverage.status == Status::Success, "rotated coverage failed");
  lanes.lanes.clear();
  for (const auto& source : coverage.lanes) {
    auto& lane = lanes.lanes.emplace_back();
    lane.start.x = source.start.x; lane.start.y = source.start.y;
    lane.end.x = source.end.x; lane.end.y = source.end.y;
  }
  for (bool direction : {false, true}) {
    for (bool order : {false, true}) {
      options.reverse_direction = direction;
      options.reverse_order = order;
      plan(lanes, options, mission);
      require(mission.targets.size() == 5 * lanes.lanes.size() + 1, "rotated target count");
      for (std::size_t i = 0; i < lanes.lanes.size(); ++i) {
        const auto& lane = lanes.lanes[order ? lanes.lanes.size() - 1 - i : i];
        const auto& a = direction ? lane.end : lane.start;
        const auto& b = direction ? lane.start : lane.end;
        const auto& t = mission.targets;
        const std::size_t k = 5 * i;
        near(t[k+2].pose.position.x, a.x); near(t[k+2].pose.position.y, a.y);
        near(t[k+3].pose.position.x, b.x); near(t[k+3].pose.position.y, b.y);
        const double dx = b.x - a.x, dy = b.y - a.y;
        const auto& p = t[k+4].pose.position;
        const auto& q = t[k+5].pose.position;
        require((q.x - p.x) * dx + (q.y - p.y) * dy < 0, "rotated return direction");
      }
    }
  }
  lanes.status = Lanes::INVALID_POLYGON;
  plan(lanes, options, mission);
  require(mission.targets.empty(), "invalid input retained targets");
}
}
SCN_TEST_ENTRY(CleaningPlanner, MissionGeometry, run)
