// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <array>
#include <cstddef>
#include <memory>
#include <vector>
#include "context.hpp"
#include "edge.hpp"
#include "mode.hpp"
#include "transition.hpp"

namespace crawler_motion_controller {
class Fsm {
public:
  Fsm();
  void reset(Context&) noexcept;
  void tick(Context&) noexcept;
  [[nodiscard]] State current() const noexcept { return current_; }
private:
  static constexpr std::size_t kCount = static_cast<std::size_t>(State::Count);
  std::array<std::unique_ptr<Mode>, kCount> modes_{};
  std::vector<std::unique_ptr<Transition>> guards_{};
  std::array<std::vector<Edge>, kCount> adjacent_{};
  State current_{State::Initialized};
  void change(State, Context&) noexcept;
  void add(State, State, std::unique_ptr<Transition>);
};
} // namespace crawler_motion_controller
