#pragma once
#include "mode.hpp"

namespace crawler_motion_controller {
class TargetMode final : public Mode {
public:
  void update(Context&) noexcept override;
};
} // namespace crawler_motion_controller
