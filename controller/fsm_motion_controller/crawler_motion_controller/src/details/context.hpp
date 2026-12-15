// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <scn_msgs/msg/crawler_mission.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "parameters.hpp"

namespace crawler_motion_controller
{
struct Context
{
  Parameters param{};
  const scn_msgs::msg::CrawlerMission * mission{nullptr};
  std::size_t target_index{0};
  nav_msgs::msg::Odometry odom{};
  bool odom_available{false};
  std::uint8_t tool_state{0};
  bool backward{false};
  bool emergency_requested{false};
  double x{0}, y{0}, yaw{0}, v_actual{0}, omega_actual{0};
  double target_x{0}, target_y{0};
  double distance{0}, along{0}, lateral{0}, heading_error{0}, line_heading{0};
  double remaining_plane{0};
  double terminal_x{0}, terminal_y{0}, terminal_heading{0};
  double rotate_goal{0}, rotate_direction{1};
  double cmd_v{0}, cmd_w{0};
  bool mode_complete{false};
  bool mode_reached{false};
  double large_error_duration{0};
  double last_abs_lateral{0};
  double improvement_total{0};
  std::chrono::steady_clock::time_point emergency_since{};

  [[nodiscard]] bool has_target() const noexcept;
  [[nodiscard]] bool target_is_pass() const noexcept;
  [[nodiscard]] bool has_following_target() const noexcept;
  void update_geometry() noexcept;
  void apply_completed_target() noexcept;
  void clear_mission() noexcept;
};
}  // namespace crawler_motion_controller
