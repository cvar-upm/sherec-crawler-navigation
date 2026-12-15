// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

namespace crawler_motion_controller {
constexpr double kPi = 3.14159265358979323846;

struct Parameters {
  double tick_s{0.02};
  double nominal_speed{0.08};
  double max_reverse_speed{0.08};
  double max_angular_speed{0.18};
  double rotation_accel{0.25};
  double linear_brake{0.07};
  double angular_brake{0.25};
  double response_delay{0.04};
  double rotate_threshold{0.22};
  double rotation_tolerance{0.025};
  double stopped_linear_tolerance{0.012};
  double stopped_angular_tolerance{0.02};
  double approach_entry_margin{0.06};
  double line_entry_distance{0.25};
  double line_entry_angle{0.25};
  double arrival_tolerance{0.025};
  double target_linear_kp{0.9};
  double target_angular_kp{1.0};
  double target_large_angle{0.65};
  double line_angular_kp{1.1};
  double line_heading_weight{1.0};
  double line_lateral_weight{0.7};
  double line_lateral_scale{0.08};
  double line_heading_deadzone{0.02};
  double line_max_heading_offset{0.10};
  double line_max_angular_speed{0.075};
  double line_critical_error{0.25};
  double line_large_error{0.12};
  double line_nonrecovering_s{0.7};
  double line_recovery_improvement{0.005};
  double max_odom_age_s{0.25};
  double emergency_hold_s{3.0};
};
} // namespace crawler_motion_controller
