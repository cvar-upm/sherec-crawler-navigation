// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "start_mode.hpp"
#include "helpers.hpp"

namespace crawler_motion_controller {
using details::clamp;
using details::wrap;
using details::sign;
using details::heading;
using details::abs_speed;
using details::allowed_speed;

void StartMode::update(Context& c) noexcept { c.cmd_v=0; c.cmd_w=0; }

} // namespace crawler_motion_controller
