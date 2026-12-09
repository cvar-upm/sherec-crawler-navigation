// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "cleaning_planner_block.hpp"

#include <cmath>
#include <string>
#include <pluginlib/class_list_macros.hpp>

namespace scn_planning {

using Lanes = scn_msgs::msg::CoverageLanesResult;
using Mission = scn_msgs::msg::CrawlerMission;
void plan(const Lanes&, const CleaningOptions&, Mission&);

bpe::BlockResult CleaningPlannerBlock::configure(const bpe::BlockConfig& config) {
  try {
    CleaningOptions options;
    if (config["reverse_direction"]) options.reverse_direction = config["reverse_direction"].as<bool>();
    if (config["reverse_order"]) options.reverse_order = config["reverse_order"].as<bool>();
    if (config["exit_distance"]) options.exit_distance = config["exit_distance"].as<double>();
    if (config["entry_distance"]) options.entry_distance = config["entry_distance"].as<double>();
    if (config["alignment_distance"]) options.alignment_distance = config["alignment_distance"].as<double>();
    if (!std::isfinite(options.exit_distance) || options.exit_distance <= 0.0 ||
        !std::isfinite(options.entry_distance) || !std::isfinite(options.alignment_distance) ||
        options.alignment_distance <= 0.0 || options.alignment_distance >= options.entry_distance)
      return bpe::BlockResult::FAILURE;
    const auto input = config["blackboard_lanes_input"].as<std::string>();
    const auto output = config["blackboard_mission_output"].as<std::string>();
    if (input.empty() || output.empty() || input == output) return bpe::BlockResult::FAILURE;
    input_.bind(input);
    output_.bind(output);
    if (config["blackboard_diagnostic_output"]) {
      const auto diagnostic = config["blackboard_diagnostic_output"].as<std::string>();
      if (diagnostic.empty() || diagnostic == input || diagnostic == output)
        return bpe::BlockResult::FAILURE;
      diagnostic_out_.bind(diagnostic);
      diagnostic_enabled_ = true;
    } else {
      diagnostic_enabled_ = false;
    }
    options_ = options;
    return bpe::BlockResult::SUCCESS;
  } catch (...) {
    return bpe::BlockResult::FAILURE;
  }
}

bpe::ExecutionResult CleaningPlannerBlock::execute() {
  auto input = input_.read_access();
  if (!input.has_new_value() || input.value().status != Lanes::SUCCESS)
    return bpe::ExecutionResult::SUCCESS;

  auto output = output_.write_access();
  auto& mission = output.value();
  try {
    plan(input.value(), options_, mission);
  } catch (...) {
    mission.targets.clear();
    if (diagnostic_enabled_) {
      try {
        auto diagnostic = diagnostic_out_.write_access();
        diagnostic.value().data = "CleaningPlanner: request " +
            std::to_string(input.value().request_id) + ": unexpected planning exception";
      } catch (...) {
        // Diagnostics are best effort, particularly on allocation failure.
      }
    }
  }
  return bpe::ExecutionResult::SUCCESS;
}

} // namespace scn_planning

PLUGINLIB_EXPORT_CLASS(scn_planning::CleaningPlannerBlock, bpe::IBlockPlugin)
