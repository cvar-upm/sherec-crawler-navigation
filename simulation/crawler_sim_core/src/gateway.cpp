// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/timing/gateway.hpp"

namespace crawler_sim
{

namespace
{
// Same-instant ordering of object-dictionary updates relative to the streaming task.
constexpr int kOdBeforeStream = priority::kGateway - 1;
constexpr int kOdAfterStream = priority::kGateway + 1;
}  // namespace

Gateway::Gateway(const GatewayParams& p, EventQueue& queue, Rng rng, SimulationSink*& sink)
: p_(p), queue_(queue), rng_(std::move(rng)), sink_(sink), clock_(p.clock)
{
}

double Gateway::stampAt(double t) const
{
  double stamp = clock_.localTime(t);
  if (p_.timestamp_resolution > 0.0) {
    stamp = std::floor(stamp / p_.timestamp_resolution + 1e-9) * p_.timestamp_resolution;
  }
  return stamp;
}

double Gateway::idealStampAt(double t_s) const
{
  // Received with no latency, stamped at the next tick of the gateway clock: never before the sample, and
  // quantised like the real gateway's whole-millisecond timestamps.
  if (p_.timestamp_resolution <= 0.0) return t_s;
  return std::ceil(t_s / p_.timestamp_resolution - 1e-9) * p_.timestamp_resolution;
}

void Gateway::onFrame(const CanFrame& frame, double, double t_end)
{
  if (!frame.payload) {
    return;  // background traffic
  }
  MeasurementPtr m = frame.payload;
  m->t_g = t_end;

  // CAN RX interrupt: the timestamp is taken right away.
  double delay = p_.processing_latency;
  if (p_.processing_jitter > 0.0) {
    delay += std::uniform_real_distribution<double>(0.0, p_.processing_jitter)(rng_);
  }
  const double t_stamp = t_end + delay;

  // When the frame's content reaches the object dictionary, and when the streaming task reads it.
  double t_od = t_stamp;
  double t_stream = t_stamp;
  bool od_first = true;
  const GatewayParams::Race& race =
      p_.race[isMotor(m->channel) ? GatewayParams::kRaceMotor
              : (m->channel == Channel::kInclinometer || m->channel == Channel::kInclinometerAccel)
                  ? GatewayParams::kRaceInclinometer
                  : GatewayParams::kRaceImu];
  switch (race.mode) {
    case GatewayParams::RaceMode::kNone:
      break;
    case GatewayParams::RaceMode::kRandom:
      od_first = std::uniform_real_distribution<double>(0.0, 1.0)(rng_) >= race.probability;
      break;
    case GatewayParams::RaceMode::kOdCycle: {
      // Strictly after the frame: a tick that coincides with the frame end has already run.
      t_od = clock_.nextTickAfter(t_end + 1e-9, race.od_update_period);
      t_stream = t_stamp + std::uniform_real_distribution<double>(
                               race.stream_delay_min, std::max(race.stream_delay_min, race.stream_delay_max))(rng_);
      od_first = t_od <= t_stream;
      break;
    }
  }
  const int ch = static_cast<int>(m->channel);
  queue_.schedule(t_od, od_first ? kOdBeforeStream : kOdAfterStream, [this, ch, m]() { od_[ch] = m; });

  const Pending pending{m, t_stamp, stampAt(t_stamp)};
  if (p_.stamp_mode == GatewayParams::StampMode::kBatch) {
    // Frames are collected and stamped / streamed together at the next flush.
    queue_.schedule(t_stamp, priority::kGateway, [this, pending]() {
      batch_.push_back(pending);
      if (!batch_scheduled_) {
        batch_scheduled_ = true;
        const double t_flush = clock_.nextTickAfter(pending.t_stamp, p_.batch_period);
        queue_.schedule(t_flush, priority::kGateway, [this, t_flush]() { flushBatch(t_flush); });
      }
    });
    return;
  }
  queue_.schedule(t_stream, priority::kGateway, [this, pending, t_stream]() { stream(pending, t_stream); });
}

void Gateway::flushBatch(double t)
{
  batch_scheduled_ = false;
  const double stamp = stampAt(t);  // same truncation as arrival stamps
  std::vector<Pending> batch;
  batch.swap(batch_);
  for (Pending p : batch) {
    p.t_stamp = t;
    p.stamp = stamp;
    stream(p, t);
  }
}

void Gateway::emitIdeal(const MeasurementPtr& m)
{
  m->t_r = m->t_q = m->t_tx = m->t_g = m->t_s;
  ideal_.emplace(std::make_pair(m->t_s, m->id), m);
  const double t_release = m->t_s + kIdealReorderWindow;
  queue_.schedule(t_release, priority::kGateway, [this, t_release]() { releaseIdeal(t_release); });
}

void Gateway::releaseIdeal(double t)
{
  // Everything sampled at least one window ago, oldest first. The dictionary is updated here
  // too, so a motor status only carries values sampled up to its own stamp. Arrival = stamp, the
  // next clock tick after the sample: the ideal gateway has no latency beyond its timestamp
  // resolution (the hold is a simulation artefact, not a modelled delay).
  while (!ideal_.empty() && ideal_.begin()->first.first + kIdealReorderWindow <= t + 1e-12) {
    const MeasurementPtr m = ideal_.begin()->second;
    ideal_.erase(ideal_.begin());
    od_[static_cast<int>(m->channel)] = m;
    const double stamp = idealStampAt(m->t_s);
    stream(Pending{m, stamp, stamp}, stamp);
  }
}

void Gateway::stream(const Pending& p, double t_out)
{
  const uint64_t seq = seq_++;
  const Channel trigger_ch = p.trigger->channel;
  const int64_t stamp_raw =
      p_.timestamp_unit > 0.0 ? static_cast<int64_t>(std::llround(p.stamp / p_.timestamp_unit)) : 0;

  auto timing = [&](const MeasurementPtr& delivered, bool fresh) {
    if (!sink_ || !delivered) {
      return;
    }
    TimingTruth tt;
    tt.gateway_seq = seq;
    tt.channel = delivered->channel;
    tt.fresh = fresh;
    tt.payload_stale = fresh && delivered != p.trigger;
    tt.trigger_id = p.trigger->id;
    tt.t_stamp = p.t_stamp;
    tt.t_out = t_out;
    tt.stamp = p.stamp;
    tt.measurement = delivered;
    sink_->onTiming(tt);
  };

  if (!isMotor(trigger_ch)) {
    // The content comes from the dictionary. Only the very first frame of a CAN ID can find
    // it empty; the real gateway would send its default values, here the frame itself is used.
    MeasurementPtr m = od_[static_cast<int>(trigger_ch)];
    if (!m) m = p.trigger;
    if (sink_) {
      if (trigger_ch == Channel::kInclinometer) {
        ObsInclination o;
        o.seq = seq;
        o.stamp = p.stamp;
        o.stamp_raw = stamp_raw;
        o.arrival = t_out;
        o.angles = Vec3(m->value[0], m->value[1], m->value[2]);
        sink_->onInclination(o);
      } else if (trigger_ch == Channel::kInclinometerAccel) {
        ObsInclinometerAccel o;
        o.seq = seq;
        o.stamp = p.stamp;
        o.stamp_raw = stamp_raw;
        o.arrival = t_out;
        o.accel = Vec3(m->value[0], m->value[1], m->value[2]);
        o.temperature = m->value[3];
        sink_->onInclinometerAccel(o);
      } else {
        ObsVector3 o;
        o.seq = seq;
        o.stamp = p.stamp;
        o.stamp_raw = stamp_raw;
        o.arrival = t_out;
        o.channel = trigger_ch;
        o.value = Vec3(m->value[0], m->value[1], m->value[2]);
        sink_->onImu(o);
      }
    }
    timing(m, true);
    return;
  }

  // Combined motor status: the latest dictionary value of all six motor TPDOs.
  if (sink_) {
    ObsMotorStatus o;
    o.seq = seq;
    o.stamp = p.stamp;
    o.stamp_raw = stamp_raw;
    o.arrival = t_out;
    for (int side = 0; side < 2; ++side) {
      ObsMotorChannel& out = o.motor[side];
      auto fresh = [&](int pdo) { return p_.report_fresh_flags && trigger_ch == motorChannel(pdo, side); };
      if (const MeasurementPtr& e = od_[static_cast<int>(motorChannel(kPdoEncoder, side))]) {
        out.encoder_valid = true;
        out.position_counts = static_cast<int64_t>(e->value[0]);
        out.velocity_rpm = e->value[1];
        out.temperature = e->value[2];
      }
      out.encoder_fresh = fresh(kPdoEncoder);
      if (const MeasurementPtr& c = od_[static_cast<int>(motorChannel(kPdoCurrent, side))]) {
        out.current_valid = true;
        out.current = c->value[0];
        out.current_filtered = c->value[1];
      }
      out.current_fresh = fresh(kPdoCurrent);
      if (const MeasurementPtr& v = od_[static_cast<int>(motorChannel(kPdoVoltage, side))]) {
        out.voltage_valid = true;
        out.voltage_power = v->value[0];
        out.voltage_logic = v->value[1];
      }
      out.voltage_fresh = fresh(kPdoVoltage);
    }
    sink_->onMotorStatus(o);
  }
  for (int pdo = 0; pdo < 3; ++pdo) {
    for (int side = 0; side < 2; ++side) {
      const Channel c = motorChannel(pdo, side);
      timing(od_[static_cast<int>(c)], c == trigger_ch);
    }
  }
}

}  // namespace crawler_sim
