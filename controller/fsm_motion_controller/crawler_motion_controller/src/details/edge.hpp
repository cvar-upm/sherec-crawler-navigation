#pragma once
#include "state.hpp"

namespace crawler_motion_controller {
class Transition;
struct Edge {
  const Transition* guard{nullptr};
  State destination{State::Emergency};
};
} // namespace crawler_motion_controller
