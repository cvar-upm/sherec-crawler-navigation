// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "context.hpp"
#include "helpers.hpp"
#include <cmath>

namespace crawler_motion_controller
{
using Target = scn_msgs::msg::CrawlerTarget;
using details::wrap;
bool Context::has_target() const noexcept
{
  return mission && target_index < mission->targets.size();
}
bool Context::target_is_pass() const noexcept
{
  return has_target() && ((mission->targets[target_index].maneuver & Target::PASS) != 0);
}
bool Context::has_following_target() const noexcept
{
  return mission && target_index + 1 < mission->targets.size();
}
void Context::clear_mission() noexcept
{
  mission      = nullptr;
  target_index = 0;
  backward     = false;
  tool_state   = 0;
}
void Context::apply_completed_target() noexcept
{
  if (has_target()) {
    const auto & target = mission->targets[target_index];
    tool_state          = target.tool_state;
    backward            = target.backward;
    ++target_index;
    if (!has_target()) clear_mission();
  }
}
void Context::update_geometry() noexcept
{
  if (!has_target()) return;
  const auto & p  = mission->targets[target_index].pose.position;
  target_x        = p.x;
  target_y        = p.y;
  const double dx = target_x - x, dy = target_y - y;
  distance = std::hypot(dx, dy);
  // Reference line goes from previous target to current target (or current robot pose for the first target).
  double ax = x, ay = y;
  if (target_index > 0) {
    const auto & previous = mission->targets[target_index - 1].pose.position;
    ax                    = previous.x;
    ay                    = previous.y;
  }
  const double sx = target_x - ax, sy = target_y - ay;
  const double norm = std::hypot(sx, sy);
  if (norm > 1e-8) {
    line_heading    = std::atan2(sy, sx);
    const double ux = sx / norm, uy = sy / norm;
    along   = dx * ux + dy * uy;
    lateral = -(x - ax) * uy + (y - ay) * ux;
  } else {
    line_heading = std::atan2(dy, dx);
    along        = distance;
    lateral      = 0;
  }
  heading_error = wrap(std::atan2(dy, dx) + (backward ? kPi : 0.0) - yaw);
}

}  // namespace crawler_motion_controller
