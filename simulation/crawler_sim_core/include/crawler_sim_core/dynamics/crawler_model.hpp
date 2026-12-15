// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <vector>

#include "crawler_sim_core/dynamics/contact_map.hpp"
#include "crawler_sim_core/dynamics/params.hpp"
#include "crawler_sim_core/geometry/surface.hpp"

namespace crawler_sim
{

/// Continuous-time model of a magnetic tracked crawler on a hull surface.
///
/// The body moves in the local tangent plane: pose (x, y, psi) in hull coordinates
/// and body-frame velocity (u, v, r). Each track is driven by a DC motor with a PI
/// speed loop. Each track touches the hull at `contact_segments` points. Every
/// contact point has a 2D LuGre bristle state, so the following are not injected.
/// They come out of the force balance between traction, gravity, magnetic adhesion
/// and friction:
/// - stiction;
/// - longitudinal slip;
/// - lateral slip;
/// - skid-steer turning resistance;
/// - gravity-driven sliding.
///
/// State layout (Eigen::VectorXd):
///   [x, y, psi, u, v, r,
///    omega_L, theta_L, xi_L, omega_R, theta_R, xi_R,      (motor speed, shaft angle, PI integral)
///    z_x, z_y for each contact point (left track first)]  (bristle deflection)
class CrawlerModel
{
public:
  enum Index : int {
    kX = 0, kY, kPsi, kU, kV, kR,
    kMotor0 = 6,  // + 3*side + {0: omega, 1: theta, 2: xi}
    kBristle0 = 12
  };
  static int motorIndex(int side, int field) { return kMotor0 + 3 * side + field; }

  struct Input
  {
    std::array<double, 2> motor_speed_ref{{0.0, 0.0}};  ///< [rad/s] on the motor shaft
  };

  struct SideDiagnostics
  {
    double motor_speed{0.0};     ///< [rad/s]
    double motor_current{0.0};   ///< [A]
    double motor_torque{0.0};    ///< electromagnetic torque [N m]
    double track_speed{0.0};     ///< belt speed relative to the body [m/s]
    double ground_speed{0.0};    ///< longitudinal hull-relative speed at the track centre line [m/s]
    double slip_velocity{0.0};   ///< track_speed - ground_speed [m/s]
    double slip_ratio{0.0};      ///< slip_velocity / max(|track_speed|, eps)
    Vec2 force{Vec2::Zero()};    ///< friction force from the hull on this track, body frame [N]
    double normal_load{0.0};     ///< [N]
    int sliding_points{0};       ///< contact points whose bristles are at the friction limit
  };

  struct Diagnostics
  {
    std::array<SideDiagnostics, 2> side;
    Vec2 accel_body{Vec2::Zero()};    ///< planar acceleration of the body origin, body frame [m/s^2]
    double yaw_accel{0.0};            ///< [rad/s^2]
    Vec3 gravity_body{Vec3::Zero()};  ///< gravity vector in the body frame [m/s^2]
    double normal_total{0.0};         ///< adhesion + gravity normal component [N]
    bool detached{false};             ///< net normal force pulls the robot off the hull
  };

  CrawlerModel(const CrawlerParams& params, const Surface& surface, const ContactMap& contacts);

  int stateSize() const { return kBristle0 + 4 * segments_; }
  int segments() const { return segments_; }

  /// Contact point position in the body frame.
  Vec2 contactPoint(int side, int i) const { return contact_points_[side * segments_ + i]; }

  Eigen::VectorXd initialState(double x, double y, double psi) const;

  /// dx/dt. If `diag` is non-null it is filled with forces, currents and slip quantities.
  void derivative(const Eigen::VectorXd& x, const Input& in, Eigen::VectorXd& dx,
                  Diagnostics* diag = nullptr) const;

  const CrawlerParams& params() const { return params_; }
  CrawlerParams& params() { return params_; }
  /// Largest integration step [s]. Bristle dynamics faster than the step can resolve (very low
  /// friction or high sliding speed) are slowed down to it, keeping their steady state; 0 = off.
  void setIntegrationStep(double h) { integration_step_ = h; }

private:
  CrawlerParams params_;
  const Surface& surface_;
  const ContactMap& contacts_;
  int segments_;
  std::vector<Vec2> contact_points_;
  double sum_x2_{0.0};
  double sum_y2_{0.0};
  double integration_step_{0.0};
};

/// Classic fixed-step RK4 step on a dynamic-size state.
template <typename F>
void rk4Step(F&& f, Eigen::VectorXd& x, double h)
{
  Eigen::VectorXd k1(x.size()), k2(x.size()), k3(x.size()), k4(x.size());
  f(x, k1);
  f(x + 0.5 * h * k1, k2);
  f(x + 0.5 * h * k2, k3);
  f(x + h * k3, k4);
  x += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

}  // namespace crawler_sim
