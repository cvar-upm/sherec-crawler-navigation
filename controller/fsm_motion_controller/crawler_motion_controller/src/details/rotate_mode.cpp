// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "rotate_mode.hpp"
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

void RotateMode::enter(Context& c) noexcept {
    c.rotate_goal = heading(c);
    c.rotate_direction = sign(wrap(c.rotate_goal - c.yaw));
    last_command_=0.0;
    c.mode_complete = false;
  }

void RotateMode::update(Context& c) noexcept {
    c.cmd_v=0;
    const double residual=c.rotate_direction*wrap(c.rotate_goal-c.yaw);
    const double angular_speed=std::abs(c.omega_actual);
    if (residual <= c.param.rotation_tolerance ||
        residual <= angular_speed*c.param.tick_s) {
      c.cmd_w=0;
      c.mode_complete=true;
    } else {
      const double w=allowed_speed(residual, c.param.angular_brake, c.param.response_delay);
      last_command_=std::min({w,c.param.max_angular_speed,
                              last_command_+c.param.rotation_accel*c.param.tick_s});
      c.cmd_w=c.rotate_direction*last_command_;
    }
  }

} // namespace crawler_motion_controller
