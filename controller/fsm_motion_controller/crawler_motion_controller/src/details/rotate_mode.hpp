// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "mode.hpp"

namespace crawler_motion_controller {
class RotateMode final : public Mode {
public:
  void enter(Context&) noexcept override;
  void update(Context&) noexcept override;
private:
  double last_command_{0.0};
};
} // namespace crawler_motion_controller
