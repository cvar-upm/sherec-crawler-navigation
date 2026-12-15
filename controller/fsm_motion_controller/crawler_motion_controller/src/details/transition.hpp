// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include "context.hpp"

namespace crawler_motion_controller {
class Transition {
public:
  virtual ~Transition();
  [[nodiscard]] virtual bool evaluate(const Context&) const noexcept = 0;
};
} // namespace crawler_motion_controller
