// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>

namespace crawler_odometry::details {

// Pure, ROS-independent geometry. Coordinates are in the initial robot's
// tangent plane: +x forward, +y left, and yaw positive counter-clockwise.
class GeometricIntegrator {
public:
  struct Pose { double x{0.0}; double y{0.0}; double yaw{0.0}; };

  void reset(double initial_yaw = 0.0) noexcept;

  // Specific-force *direction* in the robot body frame (not gravity).
  // Returns false if the projection on the body XY plane is unobservable.
  bool update_specific_force(const std::array<double, 3>& body_force,
                             double min_projection) noexcept;

  // Signed track distance increments in meters; both must be in the robot's
  // forward convention. Requires an observable orientation to integrate.
  bool integrate(double left_delta_m, double right_delta_m) noexcept;

  [[nodiscard]] const Pose& pose() const noexcept { return pose_; }
  [[nodiscard]] bool has_heading() const noexcept { return have_reference_; }
  [[nodiscard]] double last_distance() const noexcept { return last_distance_; }
  [[nodiscard]] double last_heading_delta() const noexcept { return last_heading_delta_; }

private:
  Pose pose_{};
  bool have_reference_{false};
  double initial_yaw_{0.0};
  double last_integrated_yaw_{0.0};
  double reference_x_{0.0};
  double reference_y_{0.0};
  double last_distance_{0.0};
  double last_heading_delta_{0.0};
};

// Signed modular delta for an int32 encoder (correct across one wrap).
std::int64_t encoder_delta(std::int32_t current, std::int32_t previous) noexcept;

// R_BS times a sensor-frame vector (roll/pitch/yaw in radians, XYZ intrinsic).
std::array<double, 3> sensor_to_body(const std::array<double, 3>& v,
                                      const std::array<double, 3>& rpy) noexcept;

}  // namespace crawler_odometry::details
