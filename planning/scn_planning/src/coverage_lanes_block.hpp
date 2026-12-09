// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/ischeduled_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>
#include <std_msgs/msg/string.hpp>
#include <scn_msgs/msg/coverage_request.hpp>
#include <scn_msgs/msg/coverage_lanes_result.hpp>
#include "scn_planning/coverage_lanes.hpp"

namespace scn_planning {

class CoverageLanesBlock final : public bpe::IBlockPlugin, public bpe::IScheduledBlock {
public:
  bpe::BlockResult configure(const bpe::BlockConfig&) override;
  bpe::ExecutionResult execute() override;

private:
  bpe::TypedConsumer<scn_msgs::msg::CoverageRequest> input_;
  bpe::TypedProducer<scn_msgs::msg::CoverageLanesResult> output_;
  bpe::TypedProducer<std_msgs::msg::String> diagnostic_out_;
  bool diagnostic_enabled_{false};
  CoverageOptions options_;
};

} // namespace scn_planning
