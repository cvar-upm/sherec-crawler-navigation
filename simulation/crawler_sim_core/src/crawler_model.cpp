// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/dynamics/crawler_model.hpp"

#include <algorithm>
#include <stdexcept>

namespace crawler_sim
{

CrawlerModel::CrawlerModel(const CrawlerParams& params, const Surface& surface,
                           const ContactMap& contacts)
: params_(params), surface_(surface), contacts_(contacts), segments_(params.body.contact_segments)
{
  if (segments_ < 1) {
    throw std::invalid_argument("contact_segments must be >= 1");
  }
  const double L = params_.body.track_contact_length;
  const double half_b = 0.5 * params_.body.track_separation;
  for (int side = 0; side < 2; ++side) {
    const double y = (side == kLeft) ? half_b : -half_b;
    for (int i = 0; i < segments_; ++i) {
      const double x = -0.5 * L + L * (i + 0.5) / segments_;
      contact_points_.emplace_back(x, y);
      sum_x2_ += x * x;
      sum_y2_ += y * y;
    }
  }
}

Eigen::VectorXd CrawlerModel::initialState(double x, double y, double psi) const
{
  Eigen::VectorXd s = Eigen::VectorXd::Zero(stateSize());
  s[kX] = x;
  s[kY] = y;
  s[kPsi] = psi;
  return s;
}

void CrawlerModel::derivative(const Eigen::VectorXd& s, const Input& in, Eigen::VectorXd& ds,
                              Diagnostics* diag) const
{
  const BodyParams& body = params_.body;
  const MotorParams& motor = params_.motor;
  const ContactParams& contact = params_.contact;
  const int n_pts = 2 * segments_;

  ds.setZero(s.size());

  const Vec2 pos(s[kX], s[kY]);
  const double psi = s[kPsi];
  const double u = s[kU];
  const double v = s[kV];
  const double r = s[kR];
  const Mat2 R = rot2(psi);

  // Gravity in the body frame. The body frame is the tangent frame rotated by psi about the normal.
  const Mat3 R_WT = surface_.tangentRotation(pos);
  const Vec3 g_T = R_WT.transpose() * Vec3(0.0, 0.0, -params_.gravity);
  const Vec3 g_B = rotZ(psi).transpose() * g_T;
  const Vec2 f_grav = body.mass * g_B.head<2>();

  // Motors: PI speed loop. The current is limited by the driver's current limit and by what the
  // supply voltage can push through the winding against the back-EMF.
  std::array<double, 2> track_speed{};
  std::array<double, 2> current{};
  for (int side = 0; side < 2; ++side) {
    const double omega = s[motorIndex(side, 0)];
    const double xi = s[motorIndex(side, 2)];
    const double err = in.motor_speed_ref[side] - omega;
    const double i_cmd = motor.speed_kp * err + motor.speed_ki * xi;
    const double i_hi = std::min(motor.current_limit,
                                 (motor.bus_voltage - motor.back_emf_constant * omega) / motor.winding_resistance);
    const double i_lo = std::max(-motor.current_limit,
                                 (-motor.bus_voltage - motor.back_emf_constant * omega) / motor.winding_resistance);
    current[side] = std::min(std::max(i_cmd, i_lo), i_hi);
    // Conditional integration anti-windup.
    const bool windup = (i_cmd > i_hi && err > 0.0) || (i_cmd < i_lo && err < 0.0);
    ds[motorIndex(side, 2)] = windup ? 0.0 : err;
    track_speed[side] = motor.trackSpeed(omega);
  }

  // Normal load per contact point: adhesion + gravity normal component, with quasi-static
  // load transfer from the tangential gravity acting at the centre of mass height.
  Eigen::VectorXd N(n_pts);
  std::vector<ContactProperties> props(n_pts);
  double normal_total = 0.0;
  const double grav_normal = body.mass * (-g_B.z()) / n_pts;
  for (int k = 0; k < n_pts; ++k) {
    const Vec2& cp = contact_points_[k];
    props[k] = contacts_.at(pos + R * cp);
    const double base = contact.adhesion_force * props[k].adhesion_scale / n_pts + grav_normal;
    normal_total += base;
    const double transfer = body.com_height * (f_grav.x() * cp.x() / std::max(sum_x2_, 1e-12) +
                                               f_grav.y() * cp.y() / std::max(sum_y2_, 1e-12));
    N[k] = std::max(0.0, base + transfer);
  }
  // A tolerance, not <= 0: on a vertical wall without adhesion the gravity normal is ~1e-15 N,
  // and the clipped load transfer would then still press some points onto the hull.
  const bool detached = normal_total <= 1e-6 * body.mass * params_.gravity;
  if (detached) {
    N.setZero();
  }

  // LuGre friction at each contact point (vector form, normalised by normal load). Anisotropic: the
  // isotropic model in the velocity S dv, S = diag(1, lateral ratio), and the force S f, so that the
  // friction limit is an ellipse (lateral ratio * mu sideways) and the friction never adds energy.
  const double lateral = contact.lateral_friction_ratio;
  Vec2 f_total = Vec2::Zero();
  double m_z = 0.0;
  std::array<Vec2, 2> f_side{{Vec2::Zero(), Vec2::Zero()}};
  std::array<double, 2> n_side{{0.0, 0.0}};
  std::array<int, 2> sliding{{0, 0}};
  for (int k = 0; k < n_pts; ++k) {
    const int side = k / segments_;
    const Vec2& cp = contact_points_[k];
    const Vec2 dv(u - r * cp.y() - track_speed[side], lateral * (v + r * cp.x()));
    const int zi = kBristle0 + 2 * k;
    const Vec2 z(s[zi], s[zi + 1]);
    const double speed = dv.norm();
    const double mu_s = props[k].mu_static;
    const double mu_k = props[k].mu_kinetic;
    const double sv = speed / contact.stribeck_velocity;
    const double g_lim = std::max(1e-6, mu_k + (mu_s - mu_k) * std::exp(-sv * sv));
    // Bristles beyond the limit (entering a lower-friction patch) relax at least at the Stribeck speed:
    // at zero relative speed they would otherwise keep a force above mu N.
    const double relax_speed = contact.sigma0 * z.norm() > g_lim ? std::max(speed, contact.stribeck_velocity) : speed;
    // Bristle rate sigma0 * |dv| / g_lim: explicit RK4 diverges once rate * h > ~2.8, which
    // happens at tiny friction (g_lim -> 0) or high sliding speed (e.g. falling off the hull).
    // Scaling the whole right-hand side slows the transient to ~1 step but keeps the steady
    // state, so the friction force N * g_lim is unchanged.
    const double rate = contact.sigma0 * relax_speed / g_lim;
    const double alpha = integration_step_ > 0.0 && rate * integration_step_ > 1.0
                             ? 1.0 / (rate * integration_step_)
                             : 1.0;
    const Vec2 zdot = alpha * (dv - rate * z);
    Vec2 f = -N[k] * (contact.sigma0 * z + contact.sigma1 * zdot + contact.sigma2 * dv);
    f.y() *= lateral;
    ds[zi] = zdot.x();
    ds[zi + 1] = zdot.y();
    f_total += f;
    m_z += cp.x() * f.y() - cp.y() * f.x();
    f_side[side] += f;
    n_side[side] += N[k];
    if (contact.sigma0 * z.norm() >= 0.95 * g_lim) {
      ++sliding[side];
    }
  }

  // Planar rigid body in the rotating body frame.
  const Vec2 accel = (f_total + f_grav) / body.mass;
  ds[kX] = std::cos(psi) * u - std::sin(psi) * v;
  ds[kY] = std::sin(psi) * u + std::cos(psi) * v;
  ds[kPsi] = r;
  ds[kU] = accel.x() + v * r;
  ds[kV] = accel.y() - u * r;
  ds[kR] = m_z / body.inertia_zz;

  // Motor shaft dynamics. The hull pushing the track forward loads the sprocket.
  for (int side = 0; side < 2; ++side) {
    const double omega = s[motorIndex(side, 0)];
    const double tau_em = motor.torque_constant * current[side];
    const double tau_load = motor.loadTorque(f_side[side].x(), omega);
    const double tau_fric = motor.viscous_friction * omega +
                            motor.coulomb_friction * std::tanh(omega / motor.coulomb_velocity);
    ds[motorIndex(side, 0)] = (tau_em - tau_load - tau_fric) / motor.rotor_inertia;
    ds[motorIndex(side, 1)] = omega;
  }

  if (diag) {
    for (int side = 0; side < 2; ++side) {
      SideDiagnostics& d = diag->side[side];
      const double y = contact_points_[side * segments_].y();
      d.motor_speed = s[motorIndex(side, 0)];
      d.motor_current = current[side];
      d.motor_torque = motor.torque_constant * current[side];
      d.track_speed = track_speed[side];
      d.ground_speed = u - r * y;
      d.slip_velocity = d.track_speed - d.ground_speed;
      d.slip_ratio = d.slip_velocity / std::max(std::abs(d.track_speed), 1e-2);
      d.force = f_side[side];
      d.normal_load = n_side[side];
      d.sliding_points = sliding[side];
    }
    diag->accel_body = accel;
    diag->yaw_accel = ds[kR];
    diag->gravity_body = g_B;
    diag->normal_total = normal_total;
    diag->detached = detached;
  }
}

}  // namespace crawler_sim
