// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/ischeduled_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>
#include <scn_msgs/msg/coverage_lanes_result.hpp>
#include <scn_msgs/msg/crawler_mission.hpp>
#include <std_msgs/msg/string.hpp>

namespace scn_planning {

struct CleaningOptions {
  bool reverse_direction{false};
  bool reverse_order{false};
  double exit_distance{0.20};
  double entry_distance{0.40};
  double alignment_distance{0.15};
};

class CleaningPlannerBlock final : public bpe::IBlockPlugin, public bpe::IScheduledBlock {
public:
  bpe::BlockResult configure(const bpe::BlockConfig&) override;
  bpe::ExecutionResult execute() override;

private:
  bpe::TypedConsumer<scn_msgs::msg::CoverageLanesResult> input_;
  bpe::TypedProducer<scn_msgs::msg::CrawlerMission> output_;
  bpe::TypedProducer<std_msgs::msg::String> diagnostic_out_;
  bool diagnostic_enabled_{false};
  CleaningOptions options_;
};

} // namespace scn_planning
