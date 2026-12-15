// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "mode.hpp"

namespace crawler_motion_controller {
Mode::~Mode() = default;
void Mode::enter(Context&) noexcept {}
void Mode::exit(Context&) noexcept {}
} // namespace crawler_motion_controller
