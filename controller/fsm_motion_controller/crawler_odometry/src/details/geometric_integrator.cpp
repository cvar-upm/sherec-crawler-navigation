// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "details/geometric_integrator.hpp"

#include <cmath>
#include <limits>
#include <numbers>

namespace crawler_odometry::details {
namespace {
double wrap_angle(double a) noexcept { return std::atan2(std::sin(a), std::cos(a)); }
}

void GeometricIntegrator::reset(double initial_yaw) noexcept {
  pose_ = Pose{0.0, 0.0, initial_yaw};
  initial_yaw_ = initial_yaw;
  last_integrated_yaw_ = initial_yaw;
  have_reference_ = false;
  reference_x_ = reference_y_ = 0.0;
  last_distance_ = last_heading_delta_ = 0.0;
}

bool GeometricIntegrator::update_specific_force(
    const std::array<double, 3>& force, double min_projection) noexcept {
  if (!std::isfinite(force[0]) || !std::isfinite(force[1]) ||
      !std::isfinite(force[2])) return false;
  const double norm = std::hypot(force[0], force[1], force[2]);
  if (norm < 1e-9) return false;
  const double projection = std::hypot(force[0], force[1]) / norm;
  if (projection < min_projection || projection < 1e-9) return false;

  const double x = force[0] / (norm * projection);
  const double y = force[1] / (norm * projection);
  if (!have_reference_) {
    reference_x_ = x;
    reference_y_ = y;
    have_reference_ = true;
    last_heading_delta_ = 0.0;
    return true;
  }
  // Under a positive body yaw, a world-fixed gravity vector rotates by -yaw
  // in body coordinates. The order of the cross product compensates for that.
  const double relative = std::atan2(x * reference_y_ - y * reference_x_,
                                     reference_x_ * x + reference_y_ * y);
  // initial yaw is stored before any heading reference is received.
  const double next = wrap_angle(initial_yaw_ + relative);
  last_heading_delta_ = wrap_angle(next - pose_.yaw);
  pose_.yaw = next;
  return true;
}

bool GeometricIntegrator::integrate(double left, double right) noexcept {
  if (!have_reference_ || !std::isfinite(left) || !std::isfinite(right)) return false;
  last_distance_ = 0.5 * (left + right);
  const double mean_yaw = last_integrated_yaw_ +
      0.5 * wrap_angle(pose_.yaw - last_integrated_yaw_);
  pose_.x += last_distance_ * std::cos(mean_yaw);
  pose_.y += last_distance_ * std::sin(mean_yaw);
  last_integrated_yaw_ = pose_.yaw;
  return true;
}

std::int64_t encoder_delta(std::int32_t current, std::int32_t previous) noexcept {
  std::int64_t d = static_cast<std::int64_t>(current) - previous;
  constexpr std::int64_t modulus = (std::int64_t{1} << 32);
  if (d > std::numeric_limits<std::int32_t>::max()) d -= modulus;
  if (d < std::numeric_limits<std::int32_t>::min()) d += modulus;
  return d;
}

std::array<double, 3> sensor_to_body(const std::array<double, 3>& v,
                                      const std::array<double, 3>& rpy) noexcept {
  const auto [r, p, y] = rpy;
  const double cr=std::cos(r), sr=std::sin(r);
  const double cp=std::cos(p), sp=std::sin(p);
  const double cy=std::cos(y), sy=std::sin(y);
  // Rz(yaw)*Ry(pitch)*Rx(roll).
  return {
    cy*cp*v[0] + (cy*sp*sr-sy*cr)*v[1] + (cy*sp*cr+sy*sr)*v[2],
    sy*cp*v[0] + (sy*sp*sr+cy*cr)*v[1] + (sy*sp*cr-cy*sr)*v[2],
    -sp*v[0] + cp*sr*v[1] + cp*cr*v[2]
  };
}

}  // namespace crawler_odometry::details
