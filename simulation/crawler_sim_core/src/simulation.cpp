// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/engine/simulation.hpp"

namespace crawler_sim
{

namespace
{
// Fixed random stream ids: each module keeps its noise realisation when others change.
enum Stream : uint64_t {
  kStreamBus = 1, kStreamGateway, kStreamImu, kStreamIncl, kStreamMotorL, kStreamMotorR, kStreamVibration
};
}  // namespace

Simulation::Simulation(const SimConfig& cfg) : cfg_(cfg)
{
  validateConfig(cfg_);  // also catches configurations built in code, not loaded from yaml
  for (auto& m : cfg_.motors) {
    m.bus_voltage = cfg_.crawler.motor.bus_voltage;
  }
  auto plane = std::make_unique<InclinedPlane>(cfg_.inclination_deg * kDegToRad, cfg_.heading_deg * kDegToRad,
                                               cfg_.surface_origin);
  plane_ = plane.get();
  ContactMap contacts(cfg_.contact_base);
  contacts.patches() = cfg_.patches;
  physics_ = std::make_unique<Physics>(cfg_.crawler, std::move(plane), contacts, cfg_.max_step);
  physics_->reset(cfg_.initial_x, cfg_.initial_y, cfg_.initial_yaw);

  gateway_ = std::make_unique<Gateway>(cfg_.comm.gateway, queue_, makeRng(cfg_.seed, kStreamGateway), sink_);
  if (cfg_.comm.mode == CommunicationConfig::Mode::kCan) {
    bus_ = std::make_unique<CanBus>(cfg_.comm.bus, queue_, makeRng(cfg_.seed, kStreamBus),
                                    [this](const CanFrame& f, double t0, double t1) {
                                      gateway_->onFrame(f, t0, t1);
                                    });
    bus_->startBackground(0.0);
  }
  vibration_ = std::make_unique<VibrationSource>(cfg_.vibration, makeRng(cfg_.seed, kStreamVibration));
  ctx_ = std::unique_ptr<DeviceContext>(new DeviceContext{queue_, *physics_, *gateway_, bus_.get(), vibration_.get()});

  imu_ = std::make_unique<ImuDevice>(cfg_.imu, *ctx_, makeRng(cfg_.seed, kStreamImu));
  inclinometer_ = std::make_unique<InclinometerDevice>(cfg_.inclinometer, *ctx_, makeRng(cfg_.seed, kStreamIncl));
  motors_[kLeft] = std::make_unique<MotorDriverDevice>(kLeft, cfg_.motors[kLeft], *ctx_, makeRng(cfg_.seed, kStreamMotorL));
  motors_[kRight] = std::make_unique<MotorDriverDevice>(kRight, cfg_.motors[kRight], *ctx_, makeRng(cfg_.seed, kStreamMotorR));
  imu_->start(0.0);
  inclinometer_->start(0.0);
  motors_[kLeft]->start(0.0);
  motors_[kRight]->start(0.0);

  resyncPlan();
  startSegment(0, 0.0);
  for (const auto& ev : cfg_.events) {
    queue_.schedule(ev.t, priority::kScenario, [this, ev]() {
      if (ev.adhesion_scale) setAdhesionScale(*ev.adhesion_scale);
      if (ev.mu_scale) setMuScale(*ev.mu_scale);
      if (ev.inclination_deg || ev.heading_deg) {
        setSurface(ev.inclination_deg.value_or(plane_->inclination() * kRadToDeg) * kDegToRad,
                   ev.heading_deg.value_or(plane_->heading() * kRadToDeg) * kDegToRad);
      }
    });
  }
  queue_.schedule(0.0, priority::kControl, [this]() { controlTick(0); });
  if (cfg_.truth_rate > 0.0) {
    queue_.schedule(0.0, priority::kLog, [this]() { truthTick(0); });
  }
}

Simulation::~Simulation() = default;

void Simulation::runUntil(double t)
{
  double te = 0.0;
  while (!queue_.empty() && queue_.nextTime() <= t) {
    auto fn = queue_.pop(&te);
    physics_->advanceTo(te);
    fn();
  }
  physics_->advanceTo(t);
}

void Simulation::resyncPlan()
{
  const Eigen::VectorXd& st = physics_->state();
  plan_x_ = st[CrawlerModel::kX];
  plan_y_ = st[CrawlerModel::kY];
  plan_psi_ = st[CrawlerModel::kPsi];
}

void Simulation::startSegment(std::size_t i, double t)
{
  if (i >= cfg_.command.size()) {
    if (cfg_.command_loop && !cfg_.command.empty()) {
      i = 0;
    } else {
      profile_done_ = true;
      return;
    }
  }
  seg_index_ = i;
  seg_t0_ = t;
  profile_done_ = false;
  const CommandSegment& seg = cfg_.command[i];
  if (seg.type == CommandSegment::Type::kForward) {
    seg_tx_ = plan_x_ + seg.distance * std::cos(plan_psi_);
    seg_ty_ = plan_y_ + seg.distance * std::sin(plan_psi_);
  } else if (seg.type == CommandSegment::Type::kTurn) {
    plan_psi_ += seg.angle;
  }
}

std::array<double, 2> Simulation::profileTwist(double t)
{
  // Several segments may finish in the same tick; bound the loop.
  for (std::size_t guard = 0; guard <= cfg_.command.size() && !profile_done_; ++guard) {
    const CommandSegment& seg = cfg_.command[seg_index_];
    const double elapsed = t - seg_t0_;
    const Eigen::VectorXd& st = physics_->state();
    const double x = st[CrawlerModel::kX], y = st[CrawlerModel::kY], psi = st[CrawlerModel::kPsi];

    switch (seg.type) {
      case CommandSegment::Type::kTimed:
        if (elapsed < seg.duration) return {seg.v, seg.w};
        // Open-loop motion: continue planning from wherever the robot ended up.
        if (seg.v != 0.0 || seg.w != 0.0) resyncPlan();
        break;

      case CommandSegment::Type::kForward: {
        // Follow the planned line towards the planned end point.
        const Vec2 dir(std::cos(plan_psi_), std::sin(plan_psi_));
        const Vec2 to_end(seg_tx_ - x, seg_ty_ - y);
        const double sgn = seg.distance >= 0.0 ? 1.0 : -1.0;
        const double remaining = sgn * to_end.dot(dir);
        if (remaining > 0.002 && elapsed < seg.timeout) {
          const double speed = std::min(std::abs(seg.v), std::max(0.02, 1.5 * remaining));
          // Cross-track error (> 0: robot left of the line). Steer back with a heading offset
          // proportional to it (capped), then track that heading.
          const double cross = dir.y() * to_end.x() - dir.x() * to_end.y();
          const double heading = plan_psi_ + std::clamp(-sgn * 3.0 * cross, -0.6, 0.6);
          const double w = 3.0 * wrapAngle(heading - psi);
          return {sgn * speed, std::clamp(w, -0.5, 0.5)};
        }
        plan_x_ = seg_tx_;
        plan_y_ = seg_ty_;
        break;
      }

      case CommandSegment::Type::kTurn: {
        const double err = wrapAngle(plan_psi_ - psi);
        if (std::abs(err) > 0.5 * kDegToRad && elapsed < seg.timeout) {
          const double rate = std::min(std::abs(seg.w), std::max(0.15, 2.5 * std::abs(err)));
          return {0.0, err > 0.0 ? rate : -rate};
        }
        break;
      }
    }
    startSegment(seg_index_ + 1, t);
  }
  return {0.0, 0.0};
}

std::array<double, 2> Simulation::commandedTrackSpeeds(double t)
{
  const double half_b = 0.5 * cfg_.crawler.body.track_separation;
  double v = 0.0, w = 0.0;
  switch (source_) {
    case CommandSource::kProfile: {
      if (cfg_.command.empty() || profile_held_) {
        return {0.0, 0.0};
      }
      const auto tw = profileTwist(t);
      v = tw[0];
      w = tw[1];
      break;
    }
    case CommandSource::kTwist:
    case CommandSource::kTracks:
      if (t - external_cmd_time_ > cfg_.drive.command_timeout) {
        return {0.0, 0.0};
      }
      if (source_ == CommandSource::kTracks) {
        return external_cmd_;
      }
      v = external_cmd_[0];
      w = external_cmd_[1];
      break;
  }
  return {v - w * half_b, v + w * half_b};
}

void Simulation::controlTick(uint64_t k)
{
  const double dt = 1.0 / cfg_.drive.command_rate;
  const double t = static_cast<double>(k) * dt;
  std::array<double, 2> target = commandedTrackSpeeds(t);
  // Scale both tracks together so saturation keeps the commanded curvature.
  const double vmax = cfg_.drive.max_track_speed;
  const double peak = std::max(std::abs(target[0]), std::abs(target[1]));
  if (peak > vmax) {
    target[0] *= vmax / peak;
    target[1] *= vmax / peak;
  }
  const double dv_max = cfg_.drive.max_track_accel * dt;
  for (int s = 0; s < 2; ++s) {
    track_ref_[s] += std::clamp(target[s] - track_ref_[s], -dv_max, dv_max);
    physics_->setMotorSpeedRef(s, cfg_.crawler.motor.motorSpeed(track_ref_[s]));
  }
  queue_.schedule(static_cast<double>(k + 1) * dt, priority::kControl, [this, k]() { controlTick(k + 1); });
}

void Simulation::truthTick(uint64_t k)
{
  if (sink_) {
    StateTruth st;
    st.snap = physics_->snapshot();
    st.labels = labels(st.snap);
    sink_->onState(st);
  }
  const double t_next = static_cast<double>(k + 1) / cfg_.truth_rate;
  queue_.schedule(t_next, priority::kLog, [this, k]() { truthTick(k + 1); });
}

SlipLabels Simulation::labels(const TruthSnapshot& s) const
{
  const SlipLabelParams& p = cfg_.labels;
  SlipLabels l;
  double max_track = 0.0;
  for (int side = 0; side < 2; ++side) {
    l.track_slip[side] = std::abs(s.diag.side[side].slip_velocity) > p.track_slip_velocity;
    max_track = std::max(max_track, std::abs(s.diag.side[side].track_speed));
  }
  l.lateral_slip = std::abs(s.v) > p.lateral_slip_velocity;
  l.sliding = std::hypot(s.u, s.v) > p.slide_velocity && max_track < p.slide_velocity;
  l.detached = s.diag.detached;
  return l;
}

void Simulation::setTwistCommand(double v, double w)
{
  source_ = CommandSource::kTwist;
  external_cmd_ = {v, w};
  external_cmd_time_ = time();
}

void Simulation::setTrackCommand(double v_left, double v_right)
{
  source_ = CommandSource::kTracks;
  external_cmd_ = {v_left, v_right};
  external_cmd_time_ = time();
}

void Simulation::setSurface(double inclination_rad, double heading_rad)
{
  plane_->set(inclination_rad, heading_rad);
}

void Simulation::setMuScale(double s) { physics_->contacts().setMuScale(s); }

void Simulation::setAdhesionScale(double s) { physics_->contacts().setAdhesionScale(s); }

void Simulation::teleport(double x, double y, double psi)
{
  // Motor shaft angles are kept so encoder counts stay continuous.
  Eigen::VectorXd& st = physics_->mutableState();
  st[CrawlerModel::kX] = x;
  st[CrawlerModel::kY] = y;
  st[CrawlerModel::kPsi] = psi;
  track_ref_ = {0.0, 0.0};
  external_cmd_ = {0.0, 0.0};
  for (int s = 0; s < 2; ++s) {
    physics_->setMotorSpeedRef(s, 0.0);
  }
  physics_->settle();
  resyncPlan();
  startSegment(0, time());
}

void Simulation::holdProfile(bool hold)
{
  if (profile_held_ && !hold) {
    resyncPlan();
    startSegment(0, time());
  }
  profile_held_ = hold;
}

}  // namespace crawler_sim
