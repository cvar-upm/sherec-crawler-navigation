// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "details/inertial_integrator.hpp"

#include <cmath>

namespace crawler_odometry::details {
namespace {
double wrap(double angle) noexcept {
  return std::atan2(std::sin(angle), std::cos(angle));
}
}

void InertialIntegrator::reset(double yaw) noexcept {
  pose_ = Pose{0.0, 0.0, wrap(yaw)};
  last_integrated_yaw_ = pose_.yaw;
  have_reference_ = false;
  reference_x_ = reference_y_ = reference_yaw_ = 0.0;
}

bool InertialIntegrator::integrate_gyro(double rate, double dt) noexcept {
  if (!std::isfinite(rate) || !std::isfinite(dt) || dt <= 0.0) return false;
  pose_.yaw = wrap(pose_.yaw + rate * dt);
  return true;
}

bool InertialIntegrator::correct_gravity(
    const std::array<double, 3>& force, double min_projection, double gain) noexcept {
  if (!std::isfinite(force[0]) || !std::isfinite(force[1]) ||
      !std::isfinite(force[2]) || !std::isfinite(gain) || gain < 0.0 || gain > 1.0 ||
      !std::isfinite(min_projection) || min_projection <= 0.0) return false;
  const double xy = std::hypot(force[0], force[1]);
  const double magnitude = std::hypot(xy, force[2]);
  if (!(magnitude > 1e-9) || xy / magnitude < min_projection) return false;
  const double x = force[0] / xy;
  const double y = force[1] / xy;
  if (!have_reference_) {
    reference_x_ = x;
    reference_y_ = y;
    reference_yaw_ = pose_.yaw;
    have_reference_ = true;
    return true;
  }
  const double relative = std::atan2(x * reference_y_ - y * reference_x_,
                                     reference_x_ * x + reference_y_ * y);
  const double observed_yaw = wrap(reference_yaw_ + relative);
  pose_.yaw = wrap(pose_.yaw + gain * wrap(observed_yaw - pose_.yaw));
  return true;
}

bool InertialIntegrator::integrate_tracks(double left, double right) noexcept {
  if (!std::isfinite(left) || !std::isfinite(right)) return false;
  const double mean_heading = wrap(last_integrated_yaw_ +
                                   0.5 * wrap(pose_.yaw - last_integrated_yaw_));
  const double distance = 0.5 * (left + right);
  pose_.x += distance * std::cos(mean_heading);
  pose_.y += distance * std::sin(mean_heading);
  last_integrated_yaw_ = pose_.yaw;
  return true;
}

}  // namespace crawler_odometry::details
