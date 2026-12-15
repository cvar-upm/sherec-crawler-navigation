// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/timing/devices.hpp"

#include <algorithm>
#include <cmath>

namespace crawler_sim
{

void forwardSample(DeviceContext& ctx, const MeasurementPtr& m, const ReadoutParams& readout,
                   const DeviceClock& clock, double can_tick_period, const CanTxParams& can, Rng& rng,
                   double extra_delay)
{
  if (!ctx.bus) {
    ctx.gateway.emitIdeal(m);
    return;
  }
  double t_r;
  if (readout.poll_period > 0.0) {
    t_r = clock.nextTickAfter(m->t_s + readout.latency, readout.poll_period);
  } else {
    t_r = m->t_s + readout.latency;
    if (readout.jitter > 0.0) {
      t_r += std::uniform_real_distribution<double>(0.0, readout.jitter)(rng);
    }
  }
  t_r += extra_delay;
  const double t_q = clock.nextTickAfter(t_r, can_tick_period);
  m->t_r = t_r;
  m->t_q = t_q;
  ctx.queue.schedule(t_q, priority::kDevice, [&ctx, m, can, t_q]() {
    ctx.bus->enqueue(CanFrame{can.id, can.dlc, t_q, m}, t_q);
  });
}

// ------------------------------------------------------------------------------------ IMU

namespace
{
constexpr int kGyroDie = 0;
constexpr int kAccelDie = 1;
}  // namespace

ImuDevice::ImuDevice(const ImuConfig& cfg, DeviceContext& ctx, Rng rng)
: cfg_(cfg), ctx_(ctx), rng_(std::move(rng)), mcu_clock_(cfg.clock),
  die_clock_{DeviceClock(cfg.gyro.clock), DeviceClock(cfg.accel.clock)}
{
  const ImuConfig::Stream* dies[2] = {&cfg_.gyro, &cfg_.accel};
  for (int d = 0; d < 2; ++d) {
    for (int a = 0; a < 3; ++a) {
      noise_[d][a] = NoiseChannel(dies[d]->noise, rng_);
    }
  }
}

void ImuDevice::start(double t0)
{
  if (!cfg_.enabled) {
    return;
  }
  const ImuConfig::Stream* dies[2] = {&cfg_.gyro, &cfg_.accel};
  for (int d = 0; d < 2; ++d) {
    if (dies[d]->enabled && dies[d]->rate > 0.0) {
      die_schedule_[d] = PeriodicSchedule(die_clock_[d], 1.0 / dies[d]->rate, dies[d]->phase, t0);
      scheduleConversion(d);
    }
  }
  if (cfg_.loop_rate > 0.0) {
    loop_schedule_ = PeriodicSchedule(mcu_clock_, 1.0 / cfg_.loop_rate, cfg_.loop_phase, t0);
    scheduleLoop();
  }
}

void ImuDevice::scheduleConversion(int die)
{
  const double t = die_schedule_[die].next(rng_);
  ctx_.queue.schedule(t, priority::kSample, [this, die, t]() { convert(die, t); });
}

void ImuDevice::convert(int die, double t)
{
  // The die samples the true motion and overwrites its data register.
  const TruthSnapshot snap = ctx_.physics.snapshot();
  Register& r = reg_[die];
  r.truth = (die == kGyroDie) ? gyroTruth(snap, cfg_.mounting) : accelTruth(snap, cfg_.mounting);
  // Structural vibration is a real acceleration of the board, but not part of the truth.
  const Vec3 input = (die == kGyroDie) ? r.truth
                                       : Vec3(r.truth + cfg_.mounting.R_BS.transpose() * ctx_.vibrationAt(snap, t));
  for (int a = 0; a < 3; ++a) {
    r.value[a] = noise_[die][a].apply(input[a], t, rng_);
  }
  r.t_s = t;
  r.valid = true;
  scheduleConversion(die);
}

void ImuDevice::scheduleLoop()
{
  const double t = loop_schedule_.next(rng_);
  ctx_.queue.schedule(t, priority::kDevice, [this, t]() { loop(t); });
}

void ImuDevice::loop(double t)
{
  // Read both registers back to back over SPI. Both registers are taken at the loop instant;
  // the SPI transfers (spi_read_time each) only delay t_r.
  const int order[2] = {cfg_.accel_first ? kAccelDie : kGyroDie, cfg_.accel_first ? kGyroDie : kAccelDie};
  const ImuConfig::Stream* dies[2] = {&cfg_.gyro, &cfg_.accel};
  int reads = 0;
  for (int die : order) {
    reads += dies[die]->enabled && reg_[die].valid;
  }
  const double t_read_done = t + cfg_.spi_read_time * reads;
  double t_r = t;
  double t_q = kNaN;
  int queued = 0;
  for (int die : order) {
    const Register& r = reg_[die];
    if (!dies[die]->enabled || !r.valid) {
      continue;
    }
    MeasurementPtr m = ctx_.newMeasurement(die == kGyroDie ? Channel::kGyro : Channel::kAccel, r.t_s);
    m->truth.assign(r.truth.data(), r.truth.data() + 3);
    m->value.assign(r.value.data(), r.value.data() + 3);
    t_r += cfg_.spi_read_time;
    m->t_r = t_r;
    if (!ctx_.bus) {
      ctx_.gateway.emitIdeal(m);
      continue;
    }
    // Both frames go out after the loop has read everything: the first on the next CANopen tick,
    // the second `frame_spacing_ticks` ticks later.
    if (queued == 0) {
      t_q = mcu_clock_.nextTickAfter(t_read_done, cfg_.can_tick_period);
      if (cfg_.can_tick_period > 0.0 && cfg_.first_frame_delay_probs.size() > 1) {
        const auto& w = cfg_.first_frame_delay_probs;
        const int ticks = std::discrete_distribution<int>(w.begin(), w.end())(rng_);
        t_q = mcu_clock_.trueTime(mcu_clock_.localTime(t_q) + ticks * cfg_.can_tick_period);
      }
    } else if (cfg_.can_tick_period > 0.0 && cfg_.frame_spacing_probs.size() > 1) {
      const auto& w = cfg_.frame_spacing_probs;
      const int ticks = std::discrete_distribution<int>(w.begin(), w.end())(rng_);
      t_q = mcu_clock_.trueTime(mcu_clock_.localTime(t_q) + ticks * cfg_.can_tick_period);
    }
    ++queued;
    m->t_q = t_q;
    const CanTxParams can = dies[die]->can;
    ctx_.queue.schedule(t_q, priority::kDevice, [this, m, can, t_q]() {
      ctx_.bus->enqueue(CanFrame{can.id, can.dlc, t_q, m}, t_q);
    });
  }
  scheduleLoop();
}

// --------------------------------------------------------------------------- Inclinometer

InclinometerDevice::InclinometerDevice(const InclinometerConfig& cfg, DeviceContext& ctx, Rng rng)
: cfg_(cfg), ctx_(ctx), rng_(std::move(rng)), clock_(cfg.clock), model_(cfg.model, rng_)
{
}

void InclinometerDevice::start(double t0)
{
  if (cfg_.enabled && cfg_.internal_rate > 0.0) {
    schedule_ = PeriodicSchedule(clock_, 1.0 / cfg_.internal_rate, cfg_.phase, t0);
    scheduleNext();
  }
}

void InclinometerDevice::scheduleNext()
{
  const double t = schedule_.next(rng_);
  ctx_.queue.schedule(t, priority::kSample, [this, t]() { sample(t); });
}

void InclinometerDevice::sample(double t)
{
  const TruthSnapshot snap = ctx_.physics.snapshot();
  model_.update(snap, ctx_.vibrationAt(snap, t));
  const uint64_t decimation = static_cast<uint64_t>(std::max(1, cfg_.output_decimation));
  if (count_++ % decimation == 0) {
    // Every second output is read out later (the recordings show alternating periods).
    const double extra = ((count_ - 1) / decimation) % 2 == 1 ? cfg_.alternate_delay : 0.0;
    MeasurementPtr m = ctx_.newMeasurement(Channel::kInclinometer, t);
    const Vec3 truth = model_.truth(snap);
    const InclinometerModel::Output out = model_.measure(t, rng_);
    m->truth = {truth.x(), truth.y(), truth.z()};
    m->value = {out.angles.x(), out.angles.y(), out.angles.z()};
    forwardSample(ctx_, m, cfg_.readout, clock_, cfg_.can_tick_period, cfg_.can, rng_, extra);
    if (cfg_.accel.enabled) {
      sendAccelFrame(snap, out.accel, t, m->t_r);
    }
  }
  scheduleNext();
}

void InclinometerDevice::sendAccelFrame(const TruthSnapshot& snap, const Vec3& accel, double t, double t_first)
{
  // Same sample as the angles (same filtered, noisy value), sent as a second frame a few ms later.
  // The truth is the instantaneous, unfiltered specific force.
  const Vec3 f = accelTruth(snap, cfg_.model.mounting);
  MeasurementPtr m = ctx_.newMeasurement(Channel::kInclinometerAccel, t);
  m->truth = {f.x(), f.y(), f.z(), cfg_.accel.temperature};
  m->value = {accel.x(), accel.y(), accel.z(), cfg_.accel.temperature};
  if (!ctx_.bus) {
    ctx_.gateway.emitIdeal(m);
    return;
  }
  const double delay = std::uniform_real_distribution<double>(
      cfg_.accel.delay_min, std::max(cfg_.accel.delay_min, cfg_.accel.delay_max))(rng_);
  m->t_r = t_first + delay;
  m->t_q = clock_.nextTickAfter(m->t_r, cfg_.can_tick_period);
  const CanTxParams can = cfg_.accel.can;
  const double t_q = m->t_q;
  ctx_.queue.schedule(t_q, priority::kDevice, [this, m, can, t_q]() {
    ctx_.bus->enqueue(CanFrame{can.id, can.dlc, t_q, m}, t_q);
  });
}

// ---------------------------------------------------------------------------- Motor driver

MotorDriverDevice::MotorDriverDevice(int side, const MotorDriverConfig& cfg, DeviceContext& ctx, Rng rng)
: side_(side), cfg_(cfg), ctx_(ctx), rng_(std::move(rng)), clock_(cfg.clock), encoder_(cfg.encoder),
  current_noise_(cfg.current_noise, rng_),
  voltage_noise_{NoiseChannel(cfg.voltage_noise, rng_), NoiseChannel(cfg.logic_voltage_noise, rng_)}
{
  for (int i = 0; i < 3; ++i) {
    const double rate = cfg_.pdo[i].check_rate;
    pdo_[i].check_every =
        (rate > 0.0 && cfg_.sample_rate > 0.0) ? std::max(1, static_cast<int>(std::lround(cfg_.sample_rate / rate))) : 1;
  }
}

void MotorDriverDevice::start(double t0)
{
  if (cfg_.random_phase > 0.0) {
    // The phase between the two drivers depends on when each one powered up.
    cfg_.phase += std::uniform_real_distribution<double>(0.0, cfg_.random_phase)(rng_);
  }
  for (int i = 0; i < 3; ++i) {
    pdo_[i].first_sample = static_cast<uint64_t>(std::max(0L, std::lround(cfg_.pdo[i].phase * cfg_.sample_rate)));
  }
  if (cfg_.enabled && cfg_.sample_rate > 0.0) {
    schedule_ = PeriodicSchedule(clock_, 1.0 / cfg_.sample_rate, cfg_.phase, t0);
    scheduleNext();
  }
}

void MotorDriverDevice::scheduleNext()
{
  const double t = schedule_.next(rng_);
  ctx_.queue.schedule(t, priority::kSample, [this, t]() { sample(t); });
}

void MotorDriverDevice::sample(double t)
{
  const TruthSnapshot snap = ctx_.physics.snapshot();
  const double sign = cfg_.encoder.invert ? -1.0 : 1.0;
  const double angle = snap.motor_angle[side_];
  const double current = sign * snap.diag.side[side_].motor_current;

  // Encoder TPDO: ticks, speed estimate, temperature.
  const EncoderModel::Reading enc = encoder_.sample(t, angle, rng_);
  pdo_[kPdoEncoder].value = {static_cast<double>(enc.counts), enc.rpm, enc.temperature};
  pdo_[kPdoEncoder].truth = {sign * angle * cfg_.encoder.counts_per_rev / (2.0 * kPi),
                             sign * snap.diag.side[side_].motor_speed * 60.0 / (2.0 * kPi),
                             cfg_.encoder.temperature};

  // Current TPDO: measured current and the driver's low-passed current.
  const double i_meas = current_noise_.apply(current, t, rng_);
  if (!has_sample_ || cfg_.current_filter_tau <= 0.0) {
    current_filtered_ = i_meas;
  } else {
    current_filtered_ += (1.0 - std::exp(-(t - latest_t_) / cfg_.current_filter_tau)) * (i_meas - current_filtered_);
  }
  pdo_[kPdoCurrent].value = {i_meas, current_filtered_};
  pdo_[kPdoCurrent].truth = {current, current};

  // Voltage TPDO: power supply (sags with the motor current) and logic supply.
  const double v_power = cfg_.bus_voltage - cfg_.supply_resistance * std::abs(current);
  pdo_[kPdoVoltage].value = {voltage_noise_[0].apply(v_power, t, rng_),
                             voltage_noise_[1].apply(cfg_.logic_voltage, t, rng_)};
  pdo_[kPdoVoltage].truth = {v_power, cfg_.logic_voltage};

  has_sample_ = true;
  latest_t_ = t;
  const uint64_t k = count_++;
  for (int i = 0; i < 3; ++i) {
    const uint64_t k0 = pdo_[i].first_sample;
    if (cfg_.pdo[i].enabled && k >= k0 && (k - k0) % static_cast<uint64_t>(pdo_[i].check_every) == 0) {
      evaluate(i, t);
    }
  }
  scheduleNext();
}

void MotorDriverDevice::evaluate(int i, double t)
{
  const MotorPdoConfig& cfg = cfg_.pdo[i];
  Pdo& p = pdo_[i];
  // Inhibit and event timers run on the driver clock.
  const double since_tx = clock_.localTime(t) - clock_.localTime(p.last_tx);
  const double tol = 1e-6;  // timer ticks and sample ticks of the same clock coincide up to jitter

  if (!ctx_.bus) {
    // Ideal communication: every check that respects the inhibit time, without the change rule.
    if (since_tx >= cfg.inhibit_time - tol) {
      transmit(i, t);
    }
    return;
  }

  const bool changed = !p.has_sent || p.value != p.last_sent;
  const bool timer_due = cfg.event_timer > 0.0 && since_tx >= cfg.event_timer - tol;
  if (!((cfg.on_change && changed) || timer_due) || p.tx_pending) {
    return;
  }
  if (since_tx >= cfg.inhibit_time - tol) {
    transmit(i, t);
    return;
  }
  // CANopen inhibit time: the event is remembered and served once the inhibit expires,
  // with the data that is current at that moment.
  p.tx_pending = true;
  const double t_tx = clock_.trueTime(clock_.localTime(p.last_tx) + cfg.inhibit_time);
  ctx_.queue.schedule(t_tx, priority::kDevice, [this, i, t_tx]() {
    pdo_[i].tx_pending = false;
    transmit(i, t_tx);
  });
}

void MotorDriverDevice::transmit(int i, double t)
{
  if (!has_sample_) {
    return;
  }
  Pdo& p = pdo_[i];
  MeasurementPtr m = ctx_.newMeasurement(motorChannel(i, side_), latest_t_);
  m->truth = p.truth;
  m->value = p.value;
  p.last_sent = p.value;
  p.last_tx = t;
  p.has_sent = true;
  if (!ctx_.bus) {
    ctx_.gateway.emitIdeal(m);
    return;
  }
  // t_r is the send decision, which reads the latest internal values; the controller hands
  // the frame to its CAN peripheral tx_latency (+ jitter) later.
  double t_ready = t + cfg_.tx_latency;
  if (cfg_.tx_jitter > 0.0) {
    t_ready += std::uniform_real_distribution<double>(0.0, cfg_.tx_jitter)(rng_);
  }
  const double t_q = clock_.nextTickAfter(t_ready, cfg_.can_tick_period);
  m->t_r = t;
  m->t_q = t_q;
  const CanTxParams can = cfg_.pdo[i].can;
  ctx_.queue.schedule(t_q, priority::kDevice, [this, m, can, t_q]() {
    ctx_.bus->enqueue(CanFrame{can.id, can.dlc, t_q, m}, t_q);
  });
}

}  // namespace crawler_sim
