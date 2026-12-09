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
