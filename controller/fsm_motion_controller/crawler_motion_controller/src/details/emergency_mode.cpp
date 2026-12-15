// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "emergency_mode.hpp"
#include "helpers.hpp"
#include <chrono>

namespace crawler_motion_controller {
using details::clamp;
using details::wrap;
using details::sign;
using details::heading;
using details::abs_speed;
using details::allowed_speed;

void EmergencyMode::enter(Context& c) noexcept {
    c.cmd_v=0; c.cmd_w=0; c.tool_state=0; c.emergency_requested=false;
    c.emergency_since=std::chrono::steady_clock::now();
    c.clear_mission();
  }

void EmergencyMode::update(Context& c) noexcept { c.cmd_v=0; c.cmd_w=0; c.tool_state=0; }

} // namespace crawler_motion_controller
