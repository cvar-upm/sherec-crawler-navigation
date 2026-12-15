// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "pass_mode.hpp"
#include "helpers.hpp"

namespace crawler_motion_controller {
using details::clamp;
using details::wrap;
using details::sign;
using details::heading;
using details::abs_speed;
using details::allowed_speed;

void PassMode::enter(Context& c) noexcept { c.apply_completed_target(); }

void PassMode::update(Context& c) noexcept { /* preserve most recent command for same-tick transition */ }

} // namespace crawler_motion_controller
