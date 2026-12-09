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
