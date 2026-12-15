// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <chrono>
#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/itimer_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>
#include <scn_msgs/msg/crawler_mission.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "details/context.hpp"
#include "details/fsm.hpp"

namespace crawler_motion_controller
{
class MotionControllerBlock final : public bpe::IBlockPlugin, public bpe::ITimerBlock
{
public:
  bpe::BlockResult configure(const bpe::BlockConfig &) override;
  bpe::BlockResult start() override;
  bpe::BlockResult stop() override;
  bpe::BlockResult cleanup() override;
  bpe::ExecutionResult execute() override;

private:
  bpe::TypedConsumer<nav_msgs::msg::Odometry> odom_in_;
  bpe::TypedConsumer<scn_msgs::msg::CrawlerMission> mission_in_;
  bpe::TypedProducer<geometry_msgs::msg::Twist> velocity_out_;
  bpe::TypedProducer<std_msgs::msg::UInt8> tool_state_out_;
  scn_msgs::msg::CrawlerMission mission_{};
  Context ctx_{};
  Fsm fsm_{};
  bool configured_{false};
  bool running_{false};
  bool mission_seen_{false};
  bool odom_seen_{false};
  bool odom_received_{false};
  std::chrono::steady_clock::time_point last_odom_at_{};
  void publish() noexcept;
};
}  // namespace crawler_motion_controller
