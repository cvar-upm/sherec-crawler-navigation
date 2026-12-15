// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>

namespace crawler_odometry::details {

// ROS-independent V2: gyro-propagated planar yaw, optionally corrected with
// gravity direction, plus encoder-only longitudinal displacement.
class InertialIntegrator {
public:
  struct Pose { double x{0.0}; double y{0.0}; double yaw{0.0}; };

  void reset(double initial_yaw) noexcept;
  // Angular velocity around the body normal [rad/s], integrated over dt [s].
  bool integrate_gyro(double body_yaw_rate, double dt) noexcept;
  // Complementary correction on each valid inclinometer observation.
  // Anchors the first observed gravity bearing to the current gyro heading.
  bool correct_gravity(const std::array<double, 3>& body_specific_force,
                       double min_projection, double gain) noexcept;
  bool integrate_tracks(double left_m, double right_m) noexcept;

  [[nodiscard]] const Pose& pose() const noexcept { return pose_; }
  [[nodiscard]] bool has_gravity_reference() const noexcept { return have_reference_; }

private:
  Pose pose_{};
  double last_integrated_yaw_{0.0};
  bool have_reference_{false};
  double reference_x_{0.0};
  double reference_y_{0.0};
  double reference_yaw_{0.0};
};

}  // namespace crawler_odometry::details
