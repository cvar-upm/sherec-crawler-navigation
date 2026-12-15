// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "context.hpp"

namespace crawler_motion_controller {
class Mode {
public:
  virtual ~Mode();
  virtual void enter(Context&) noexcept;
  virtual void update(Context&) noexcept = 0;
  virtual void exit(Context&) noexcept;
};
} // namespace crawler_motion_controller
