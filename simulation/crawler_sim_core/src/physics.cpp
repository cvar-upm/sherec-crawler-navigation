// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/dynamics/physics.hpp"

#include <algorithm>

namespace crawler_sim
{

Physics::Physics(const CrawlerParams& params, std::unique_ptr<Surface> surface,
                 const ContactMap& contacts, double max_step)
: surface_(std::move(surface)),
  contacts_(contacts),
  model_(params, *surface_, contacts_),
  max_step_(max_step)
{
  model_.setIntegrationStep(max_step_);
  state_ = model_.initialState(0.0, 0.0, 0.0);
}

void Physics::reset(double x, double y, double psi)
{
  state_ = model_.initialState(x, y, psi);
  input_ = CrawlerModel::Input{};
  settle();
}

void Physics::settle()
{
  using M = CrawlerModel;
  for (int i = M::kU; i <= M::kR; ++i) state_[i] = 0.0;
  for (int side = 0; side < 2; ++side) {
    state_[M::motorIndex(side, 0)] = 0.0;
    state_[M::motorIndex(side, 2)] = 0.0;
  }
  const int n_pts = 2 * model_.segments();
  state_.segment(M::kBristle0, 2 * n_pts).setZero();

  // Normal loads and gravity with unloaded bristles.
  Eigen::VectorXd ds;
  CrawlerModel::Diagnostics d;
  model_.derivative(state_, input_, ds, &d);
  const ContactParams& cp = model_.params().contact;
  const double n_total = d.side[kLeft].normal_load + d.side[kRight].normal_load;
  if (n_total <= 0.0) {
    return;
  }
  // Uniform bristle deflection whose friction cancels tangential gravity: N_i * sigma0 * S z = share.
  const Vec2 f_grav = model_.params().body.mass * d.gravity_body.head<2>();
  Vec2 z = f_grav / (cp.sigma0 * n_total);
  z.y() /= cp.lateral_friction_ratio;
  const Vec2 pos(state_[M::kX], state_[M::kY]);
  const Mat2 R = rot2(state_[M::kPsi]);
  Vec2 f_side[2] = {Vec2::Zero(), Vec2::Zero()};
  for (int k = 0; k < n_pts; ++k) {
    const int side = k / model_.segments();
    const double mu_s = contacts_.at(pos + R * model_.contactPoint(side, k % model_.segments())).mu_static;
    Vec2 zk = z;
    const double limit = 0.999 * mu_s / cp.sigma0;
    if (zk.norm() > limit) {
      zk *= limit / zk.norm();
    }
    state_.segment<2>(M::kBristle0 + 2 * k) = zk;
    f_side[side] += -d.side[side].normal_load / model_.segments() * cp.sigma0 * Vec2(zk.x(), cp.lateral_friction_ratio * zk.y());
  }
  // Motor current that holds the track against the hull reaction.
  const MotorParams& mp = model_.params().motor;
  for (int side = 0; side < 2; ++side) {
    const double tau_load = mp.loadTorque(f_side[side].x(), 0.0);
    const double current = std::clamp(tau_load / mp.torque_constant, -mp.current_limit, mp.current_limit);
    if (mp.speed_ki > 0.0) {
      state_[M::motorIndex(side, 2)] = current / mp.speed_ki;
    }
  }
}

void Physics::advanceTo(double t)
{
  auto f = [this](const Eigen::VectorXd& s, Eigen::VectorXd& ds) { model_.derivative(s, input_, ds); };
  while (t - t_ > 1e-12) {
    const double h = std::min(max_step_, t - t_);
    rk4Step(f, state_, h);
    t_ += h;
  }
  t_ = std::max(t_, t);
}

TruthSnapshot Physics::snapshot() const
{
  TruthSnapshot snap;
  Eigen::VectorXd ds;
  model_.derivative(state_, input_, ds, &snap.diag);

  using M = CrawlerModel;
  snap.t = t_;
  snap.x = state_[M::kX];
  snap.y = state_[M::kY];
  snap.psi = state_[M::kPsi];
  snap.u = state_[M::kU];
  snap.v = state_[M::kV];
  snap.r = state_[M::kR];
  snap.accel_body = snap.diag.accel_body;
  snap.yaw_accel = snap.diag.yaw_accel;
  snap.gravity_body = snap.diag.gravity_body;

  const Vec2 pos(snap.x, snap.y);
  snap.R_WB = surface_->tangentRotation(pos) * rotZ(snap.psi);
  snap.p_W = surface_->pointToWorld(pos);
  for (int side = 0; side < 2; ++side) {
    snap.motor_angle[side] = state_[M::motorIndex(side, 1)];
    snap.motor_speed_ref[side] = input_.motor_speed_ref[side];
  }
  return snap;
}

}  // namespace crawler_sim
