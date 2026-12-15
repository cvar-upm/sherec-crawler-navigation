// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "mode.hpp"

namespace scn_motion_controller {
class TargetMode final : public Mode {
public:
  void update(Context&) noexcept override;
};
} // namespace scn_motion_controller
