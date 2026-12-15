// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "state.hpp"

namespace crawler_motion_controller {
class Transition;
struct Edge {
  const Transition* guard{nullptr};
  State destination{State::Emergency};
};
} // namespace crawler_motion_controller
