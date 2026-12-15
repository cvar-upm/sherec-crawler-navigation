// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <cstdint>

namespace crawler_motion_controller {
enum class State : std::uint8_t {Initialized, Start, Rotate, Target, Line, Terminal, Pass, Stop, Emergency, Count};
} // namespace crawler_motion_controller
