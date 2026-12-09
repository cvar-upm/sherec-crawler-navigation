#pragma once
#include <cstdint>

namespace crawler_motion_controller {
enum class State : std::uint8_t {Initialized, Start, Rotate, Target, Line, Terminal, Pass, Stop, Emergency, Count};
} // namespace crawler_motion_controller
