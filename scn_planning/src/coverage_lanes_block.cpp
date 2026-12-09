// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "coverage_lanes_block.hpp"

#include <string>
#include <pluginlib/class_list_macros.hpp>

namespace scn_planning {
using Request = scn_msgs::msg::CoverageRequest;
using Result = scn_msgs::msg::CoverageLanesResult;

void plan(const Request&, const CoverageOptions&, Result&);

bpe::BlockResult CoverageLanesBlock::configure(const bpe::BlockConfig& config) {
  try {
    CoverageOptions options;
    if (config["optimization"]) {
      const auto policy = config["optimization"].as<std::string>();
      if (policy == "min_lanes") options.optimization = Optimization::MinLanes;
      else if (policy == "fixed_heading") options.optimization = Optimization::FixedHeading;
      else return bpe::BlockResult::FAILURE;
    }
    if (config["overlap"]) options.overlap = config["overlap"].as<double>();
    if (config["fixed_heading"]) options.fixed_heading = config["fixed_heading"].as<double>();
    if (config["geometry_tolerance"]) options.geometry_tolerance = config["geometry_tolerance"].as<double>();
    if (config["max_vertices"]) options.max_vertices = config["max_vertices"].as<std::size_t>();
    if (config["max_lanes"]) options.max_lanes = config["max_lanes"].as<std::size_t>();
    if (!valid_options(options)) return bpe::BlockResult::FAILURE;
    const auto input = config["blackboard_request_input"].as<std::string>();
    const auto output = config["blackboard_lanes_output"].as<std::string>();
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

bpe::ExecutionResult CoverageLanesBlock::execute() {
  auto input = input_.read_access();
  if (!input.has_new_value()) return bpe::ExecutionResult::SUCCESS;

  auto output = output_.write_access();
  auto& result = output.value();
  try {
    plan(input.value(), options_, result);
  } catch (...) {
    result.lanes.clear();
    result.status = Result::PLANNING_ERROR;
  }
  if (diagnostic_enabled_ && result.status != Result::SUCCESS) {
    try {
      const char* reason = result.status == Result::INVALID_POLYGON ? "invalid polygon" :
          result.status == Result::INVALID_WORKING_WIDTH ? "invalid working width" : "planning error";
      auto diagnostic = diagnostic_out_.write_access();
      diagnostic.value().data = "CoverageLanes: request " +
          std::to_string(result.request_id) + ": " + reason;
    } catch (...) {
      // Diagnostics are best effort and must not mask the planning result.
    }
  }
  return bpe::ExecutionResult::SUCCESS;
}

} // namespace scn_planning

PLUGINLIB_EXPORT_CLASS(scn_planning::CoverageLanesBlock, bpe::IBlockPlugin)
