#pragma once
#include "context.hpp"

namespace crawler_motion_controller {
class Transition {
public:
  virtual ~Transition();
  [[nodiscard]] virtual bool evaluate(const Context&) const noexcept = 0;
};
} // namespace crawler_motion_controller
