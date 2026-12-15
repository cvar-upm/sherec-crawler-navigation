// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "line_mode.hpp"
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

void LineMode::enter(Context& c) noexcept {
    c.large_error_duration=0; c.improvement_total=0;
    c.last_abs_lateral=std::abs(c.lateral);
  }

void LineMode::update(Context& c) noexcept {
    const double e_heading=wrap(heading(c)-c.yaw);
    const double eh=std::abs(e_heading)<c.param.line_heading_deadzone ? 0.0 : e_heading;
    const double normalized=c.lateral/c.param.line_lateral_scale;
    // lateral is signed left of the oriented travel segment; reverse steering when backing.
    const double lateral_correction=-sign(c.backward?-1.0:1.0)*
      c.param.line_max_heading_offset*std::tanh(normalized*normalized*normalized);
    const double correction=c.param.line_heading_weight*eh +
                           c.param.line_lateral_weight*lateral_correction;
    c.cmd_w=clamp(c.param.line_angular_kp*correction,
                  -c.param.line_max_angular_speed,c.param.line_max_angular_speed);
    c.cmd_v=(c.backward?-1.0:1.0)*abs_speed(c);
    const double abs_lat=std::abs(c.lateral);
    if(abs_lat>c.param.line_critical_error) c.emergency_requested=true;
    if(abs_lat>c.param.line_large_error) {
      c.large_error_duration+=c.param.tick_s;
      c.improvement_total+=c.last_abs_lateral-abs_lat;
      if(c.large_error_duration>=c.param.line_nonrecovering_s) {
        if(c.improvement_total<c.param.line_recovery_improvement)
          c.emergency_requested=true;
        c.large_error_duration=0;
        c.improvement_total=0;
      }
    } else {
      c.large_error_duration=0;
      c.improvement_total=0;
    }
    c.last_abs_lateral=abs_lat;
  }

} // namespace crawler_motion_controller
