// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "helpers.hpp"
#include <algorithm>
#include <cmath>

namespace crawler_motion_controller::details {
double clamp(double x, double lo, double hi) noexcept {
  return std::clamp(x, lo, hi);
}
double wrap(double x) noexcept { return std::atan2(std::sin(x), std::cos(x)); }
double sign(double x) noexcept { return x < 0 ? -1.0 : 1.0; }
double heading(const Context& c) noexcept {
  return wrap(c.line_heading + (c.backward ? kPi : 0.0));
}
double abs_speed(const Context& c) noexcept {
  return c.backward ? c.param.max_reverse_speed : c.param.nominal_speed;
}
double stop_distance(double speed, double deceleration, double delay) noexcept {
  return speed * delay + speed * speed / (2.0 * deceleration);
}
double allowed_speed(double remaining, double decel, double delay) noexcept {
  const double d = std::max(0.0, remaining);
  // Solve v*delay + v*v/(2*a) <= distance.
  return std::max(0.0, -decel * delay + std::sqrt(decel*decel*delay*delay + 2.0*decel*d));
}
double yaw_from(const geometry_msgs::msg::Quaternion& q) noexcept {
  return std::atan2(2.0 * (q.w*q.z + q.x*q.y),
                    1.0 - 2.0 * (q.y*q.y + q.z*q.z));
}


} // namespace crawler_motion_controller::details
