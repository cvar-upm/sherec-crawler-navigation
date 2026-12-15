// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "target_mode.hpp"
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

void TargetMode::update(Context& c) noexcept {
    c.cmd_v=0; c.cmd_w=0;
    const double e=c.heading_error;
    c.cmd_w=clamp(c.param.target_angular_kp*e,
                  -c.param.max_angular_speed,c.param.max_angular_speed);
    const double factor=clamp(1.0-std::abs(e)/c.param.target_large_angle,0.0,1.0);
    c.cmd_v=(c.backward?-1.0:1.0)*
            std::min(abs_speed(c),c.param.target_linear_kp*c.distance)*factor;
  }

} // namespace crawler_motion_controller
