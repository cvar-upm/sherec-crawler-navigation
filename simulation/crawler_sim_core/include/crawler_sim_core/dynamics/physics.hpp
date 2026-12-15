// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>

#include "crawler_sim_core/dynamics/crawler_model.hpp"

namespace crawler_sim
{

/// Complete ground truth of the robot at one instant. Sensors sample this at their true
/// sampling time; it is never visible to an estimator.
struct TruthSnapshot
{
  double t{0.0};
  // Pose on the hull (tangent-plane coordinates).
  double x{0.0}, y{0.0}, psi{0.0};
  // Body-frame velocity and acceleration.
  double u{0.0}, v{0.0}, r{0.0};
  Vec2 accel_body{Vec2::Zero()};
  double yaw_accel{0.0};
  // World-frame pose of base_link (origin on the contact plane, centred between the tracks).
  Mat3 R_WB{Mat3::Identity()};
  Vec3 p_W{Vec3::Zero()};
  Vec3 gravity_body{Vec3::Zero()};
  // Drive train.
  std::array<double, 2> motor_angle{{0.0, 0.0}};  ///< motor shaft angle [rad]
  std::array<double, 2> motor_speed_ref{{0.0, 0.0}};
  CrawlerModel::Diagnostics diag;
};

/// Integrates the crawler model with fixed-size RK4 sub-steps. It can advance to any
/// requested time, which lets the event engine stop exactly at each sampling instant.
class Physics
{
public:
  Physics(const CrawlerParams& params, std::unique_ptr<Surface> surface, const ContactMap& contacts,
          double max_step);
  Physics(const Physics&) = delete;
  Physics& operator=(const Physics&) = delete;

  /// Place the robot at rest at a pose, in static equilibrium (see settle()).
  void reset(double x, double y, double psi);

  /// Zero all velocities and pre-load bristles and motor PI integrators so that gravity is
  /// balanced. Without this the robot would be "dropped" onto the hull, and the transient
  /// could break static friction near the limit. If friction cannot hold the robot, the
  /// bristles are left at the friction limit and the robot starts to slide.
  void settle();
  void advanceTo(double t);

  double time() const { return t_; }
  const Eigen::VectorXd& state() const { return state_; }
  Eigen::VectorXd& mutableState() { return state_; }

  void setMotorSpeedRef(int side, double omega) { input_.motor_speed_ref[side] = omega; }

  TruthSnapshot snapshot() const;

  ContactMap& contacts() { return contacts_; }
  const ContactMap& contacts() const { return contacts_; }

private:
  std::unique_ptr<Surface> surface_;
  ContactMap contacts_;
  CrawlerModel model_;
  double max_step_;
  double t_{0.0};
  Eigen::VectorXd state_;
  CrawlerModel::Input input_;
};

}  // namespace crawler_sim
