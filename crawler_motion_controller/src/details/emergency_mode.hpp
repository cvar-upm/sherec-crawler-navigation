#pragma once
#include "mode.hpp"

namespace crawler_motion_controller {
class EmergencyMode final : public Mode {
public:
  void enter(Context&) noexcept override;
  void update(Context&) noexcept override;
};
} // namespace crawler_motion_controller
