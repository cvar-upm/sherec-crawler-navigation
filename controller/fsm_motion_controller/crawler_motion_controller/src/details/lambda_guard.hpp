// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <functional>
#include "transition.hpp"

namespace crawler_motion_controller {
class LambdaGuard final : public Transition {
public:
  explicit LambdaGuard(std::function<bool(const Context&)> fn);
  bool evaluate(const Context& c) const noexcept override;
private:
  std::function<bool(const Context&)> fn_;
};
} // namespace crawler_motion_controller
