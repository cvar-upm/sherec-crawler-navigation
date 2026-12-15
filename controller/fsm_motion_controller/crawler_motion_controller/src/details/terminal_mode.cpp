// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "terminal_mode.hpp"
#include "helpers.hpp"
#include <algorithm>
#include <cmath>

namespace crawler_motion_controller {
using details::clamp;
using details::wrap;
using details::sign;
using details::heading;
using details::abs_speed;
using details::allowed_speed;

void TerminalMode::enter(Context& c) noexcept {
    c.terminal_heading=c.yaw;
    c.terminal_x=c.target_x;
    c.terminal_y=c.target_y;
    c.mode_complete=false;
  }

void TerminalMode::update(Context& c) noexcept {
    const double direction=c.terminal_heading+(c.backward?kPi:0.0);
    const double ux=std::cos(direction), uy=std::sin(direction);
    const double remaining=(c.terminal_x-c.x)*ux+(c.terminal_y-c.y)*uy;
    c.remaining_plane=remaining;
    c.cmd_w=0;
    const double v=std::max(0.0,c.backward?-c.v_actual:c.v_actual);
    if(remaining<=0 || remaining<=v*c.param.tick_s ||
       remaining<=c.param.arrival_tolerance) {
      c.cmd_v=0;
      c.mode_complete=true;
    } else {
      const double cap=allowed_speed(remaining,c.param.linear_brake,c.param.response_delay);
      c.cmd_v=(c.backward?-1.0:1.0)*std::min(abs_speed(c),cap);
    }
  }

} // namespace crawler_motion_controller
