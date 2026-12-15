// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once
#include <geometry_msgs/msg/quaternion.hpp>
#include "context.hpp"

namespace crawler_motion_controller::details {
double clamp(double x, double lo, double hi) noexcept;
double wrap(double x) noexcept;
double sign(double x) noexcept;
double heading(const Context& c) noexcept;
double abs_speed(const Context& c) noexcept;
double stop_distance(double speed, double deceleration, double delay) noexcept;
double allowed_speed(double remaining, double decel, double delay) noexcept;
double yaw_from(const geometry_msgs::msg::Quaternion& q) noexcept;
} // namespace crawler_motion_controller::details
