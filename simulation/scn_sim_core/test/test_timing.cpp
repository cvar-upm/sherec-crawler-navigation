// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Checks of the discrete-event timing, CAN bus and gateway models.

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>

#include <gtest/gtest.h>

#include "scn_sim_core/engine/simulation.hpp"

using namespace crawler_sim;

namespace
{

SimConfig defaults()
{
  return loadConfig({CRAWLER_SIM_CONFIG_DIR "/default.yaml"});
}

struct Recorder : SimulationSink
{
  void onState(const StateTruth& s) override { log << "S" << s.snap.t << ',' << s.snap.x << ',' << s.snap.y << '\n'; }
  void onImu(const ObsVector3& o) override
  {
    imu.push_back(o);
    log << "I" << o.seq << ',' << o.stamp << ',' << o.value.transpose() << '\n';
  }
  void onInclination(const ObsInclination& o) override { log << "N" << o.seq << ',' << o.angles.x() << '\n'; }
  void onMotorStatus(const ObsMotorStatus& o) override
  {
    motor.push_back(o);
    log << "M" << o.seq << ',' << o.motor[0].position_counts << ',' << o.motor[1].velocity_rpm << ','
        << o.motor[0].current << '\n';
  }
  void onTiming(const TimingTruth& t) override
  {
    timings.push_back(t);
    log << "T" << t.gateway_seq << ',' << t.measurement->t_s << ',' << t.stamp << '\n';
  }
  std::ostringstream log;
  std::vector<TimingTruth> timings;
  std::vector<ObsVector3> imu;
  std::vector<ObsMotorStatus> motor;
};

}  // namespace

TEST(Timing, SameSeedIsBitIdentical)
{
  SimConfig c = defaults();
  std::string runs[2];
  for (auto& out : runs) {
    Simulation sim(c);
    Recorder rec;
    rec.log.precision(17);
    sim.setSink(&rec);
    sim.runUntil(3.0);
    out = rec.log.str();
  }
  EXPECT_FALSE(runs[0].empty());
  EXPECT_EQ(runs[0], runs[1]);

  c.seed = 7;
  Simulation sim(c);
  Recorder rec;
  rec.log.precision(17);
  sim.setSink(&rec);
  sim.runUntil(3.0);
  EXPECT_NE(runs[0], rec.log.str());
}

TEST(Timing, TimeChainIsCausal)
{
  SimConfig c = defaults();
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(5.0);
  ASSERT_GT(rec.timings.size(), 1000u);
  const double res = c.comm.gateway.timestamp_resolution;
  for (const auto& t : rec.timings) {
    if (!t.fresh) continue;
    const Measurement& m = *t.measurement;
    EXPECT_LE(m.t_s, m.t_r);
    EXPECT_LE(m.t_r, m.t_q);
    EXPECT_LE(m.t_q, m.t_tx);
    EXPECT_LT(m.t_tx, m.t_g);
    EXPECT_LE(m.t_g, t.t_stamp);
    EXPECT_LE(t.t_stamp, t.t_out);
    EXPECT_GE(t.stamp, t.t_stamp - res - 1e-12);  // gateway clock has no offset in defaults
    EXPECT_LE(t.stamp, t.t_stamp + 1e-12);
    EXPECT_EQ(t.payload_stale, m.id != t.trigger_id);
  }
}

TEST(Timing, ArrivalIsTheGatewayOutputTime)
{
  // The observable arrival time equals the true emission time of the same gateway output, and
  // grows with the gateway sequence.
  SimConfig c = defaults();
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(3.0);

  std::map<uint64_t, double> t_out;
  for (const auto& t : rec.timings) t_out[t.gateway_seq] = t.t_out;
  std::map<uint64_t, double> arrival;
  for (const auto& o : rec.imu) arrival[o.seq] = o.arrival;
  for (const auto& o : rec.motor) arrival[o.seq] = o.arrival;
  ASSERT_GT(arrival.size(), 100u);

  double previous = -1.0;
  for (const auto& [seq, time] : arrival) {
    ASSERT_EQ(t_out.count(seq), 1u);
    EXPECT_DOUBLE_EQ(time, t_out[seq]);
    EXPECT_GE(time, previous);
    previous = time;
  }
}

TEST(Timing, MotorPdoRespectsInhibitTimeAndReportsAtStandstill)
{
  SimConfig c = defaults();
  c.comm.gateway.setRace({GatewayParams::RaceMode::kNone});
  c.command = {{1.0, 0.0, 0.0}, {4.0, 0.2, 0.0}, {5.0, 0.0, 0.0}};
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(12.0);

  for (const auto side : {kLeft, kRight}) {
    const auto channel = motorChannel(kPdoEncoder, side);
    const auto& cfg = c.motors[side].pdo[kPdoEncoder];
    ASSERT_GT(cfg.event_timer, 0.0);
    ASSERT_GT(cfg.check_rate, 0.0);

    std::vector<double> tq;
    for (const auto& t : rec.timings) {
      if (t.fresh && t.channel == channel) tq.push_back(t.measurement->t_r);
    }
    ASSERT_GT(tq.size(), 20u);
    // Initial feedback on both motors, despite the stationary command and the power-up phase.
    EXPECT_LT(tq.front(), 0.25);

    // Event timers are checked on sampling ticks; clock jitter can defer an expired timer
    // by one check interval. Allow 10 ms for timing effects and the final gateway delivery.
    const double max_gap = cfg.event_timer + 1.0 / cfg.check_rate + 0.01;
    for (std::size_t i = 1; i < tq.size(); ++i) {
      EXPECT_GE(tq[i] - tq[i - 1], cfg.inhibit_time * (1.0 - 1e-4));
      EXPECT_LE(tq[i] - tq[i - 1], max_gap);
    }
    // Feedback must continue until the end of the run, long after the stop command at t=5 s.
    EXPECT_GT(tq.back(), 12.0 - max_gap);
  }
}

TEST(Timing, CombinedMotorStatusMarksStaleSide)
{
  SimConfig c = defaults();
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(5.0);
  std::size_t stale = 0;
  for (const auto& t : rec.timings) {
    if (isMotor(t.channel) && !t.fresh) {
      ++stale;
      // A stale field is older than the message that carries it.
      EXPECT_LT(t.measurement->t_g, t.t_out);
    }
  }
  EXPECT_GT(stale, 10u);
}

TEST(Timing, IdealModeStampsAreTheNextTickAfterSampling)
{
  SimConfig c = defaults();
  c.comm.mode = CommunicationConfig::Mode::kIdeal;
  const double resolution = c.comm.gateway.timestamp_resolution;
  ASSERT_GT(resolution, 0.0);
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(2.0);
  ASSERT_FALSE(rec.timings.empty());
  for (const auto& t : rec.timings) {
    if (t.fresh) {
      EXPECT_GE(t.stamp, t.measurement->t_s - 1e-12);
      EXPECT_LT(t.stamp, t.measurement->t_s + resolution);
      EXPECT_NEAR(std::remainder(t.stamp, resolution), 0.0, 1e-9);
    }
  }
}

TEST(Timing, IdealModeOutputsAreInStampOrder)
{
  // Devices hand samples over after taking them (IMU loop, motor send decision); the ideal
  // gateway must still emit them in sampling-time order, or a filter sees them out of order.
  SimConfig c = defaults();
  c.comm.mode = CommunicationConfig::Mode::kIdeal;
  c.command = {{0.5, 0.0, 0.0}, {3.0, 0.2, 0.3}};
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(3.0);
  std::map<uint64_t, double> stamp;
  for (const auto& o : rec.imu) stamp[o.seq] = o.stamp;
  for (const auto& o : rec.motor) stamp[o.seq] = o.stamp;
  ASSERT_GT(stamp.size(), 200u);
  double previous = -1.0;
  for (const auto& [seq, s] : stamp) {
    EXPECT_GE(s, previous) << "seq " << seq;
    previous = s;
  }
  for (const auto& o : rec.imu) EXPECT_DOUBLE_EQ(o.arrival, o.stamp);
}

// One IMU board loop sends an accelerometer and a gyroscope frame back to back at 125 kbit/s,
// so their 0.1 ms stamps differ by 0 or 10.
TEST(Timing, ImuFramePairStampsDifferByZeroOrOneTick)
{
  SimConfig c = defaults();
  c.comm.gateway.setRace({GatewayParams::RaceMode::kNone});
  c.imu.frame_spacing_probs = {1.0};  // always back to back (the default also delays some by 2-3 ticks)
  c.imu.first_frame_delay_probs = {1.0};
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(10.0);
  ASSERT_GT(rec.imu.size(), 900u);  // 50 Hz x 2 frames
  std::size_t pairs = 0, zero = 0, one = 0, interleaved = 0;
  for (std::size_t i = 0; i + 1 < rec.imu.size(); i += 2) {
    const auto& a = rec.imu[i];
    const auto& b = rec.imu[i + 1];
    ASSERT_NE(a.channel, b.channel);
    // Frames of other devices can delay a pair by up to ~2 frame times.
    if (i + 2 < rec.imu.size()) {
      EXPECT_NEAR(rec.imu[i + 2].stamp - a.stamp, 0.02, 0.0025);
    }
    const int64_t d = b.stamp_raw - a.stamp_raw;
    if (b.seq != a.seq + 1) {
      // A motor TPDO with a lower CAN ID won arbitration between the two IMU frames.
      ++interleaved;
      continue;
    }
    EXPECT_TRUE(d == 0 || d == 10) << "pair " << i << ": " << d;
    zero += d == 0;
    one += d == 10;
    ++pairs;
  }
  // Which of the two occurs depends on the slowly drifting phase between the board MCU and
  // the gateway clock, so a short run may show mostly one of them.
  EXPECT_EQ(zero + one, pairs);
  EXPECT_GT(pairs, 400u);
  EXPECT_LT(interleaved, pairs / 4);

  // The two readings of a pair were converted at different instants: data age differs.
  double max_age_gyro = 0.0, max_age_accel = 0.0;
  for (const auto& t : rec.timings) {
    const double age = t.measurement->t_r - t.measurement->t_s;
    if (t.channel == Channel::kGyro) max_age_gyro = std::max(max_age_gyro, age);
    if (t.channel == Channel::kAccel) max_age_accel = std::max(max_age_accel, age);
  }
  EXPECT_LT(max_age_gyro, 1.2e-3);
  EXPECT_GT(max_age_accel, 2.0e-3);
  EXPECT_LT(max_age_accel, 2.7e-3);
}

// Gateway race: stamped frame, content from the dictionary that still holds the previous one.
// The inclinometer sends angles and acceleration of one sample as two frames a few ms apart.
TEST(Timing, InclinometerSendsTwoFramesPerSample)
{
  SimConfig c = defaults();
  c.comm.gateway.setRace({GatewayParams::RaceMode::kNone});
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(5.0);
  std::map<double, std::vector<const TimingTruth*>> by_sample;  // t_s -> both frames
  for (const auto& t : rec.timings) {
    if (t.channel == Channel::kInclinometer || t.channel == Channel::kInclinometerAccel) {
      by_sample[t.measurement->t_s].push_back(&t);
    }
  }
  ASSERT_GT(by_sample.size(), 90u);  // 20 Hz
  for (const auto& [ts, frames] : by_sample) {
    if (frames.size() != 2) continue;  // last sample may be in flight
    EXPECT_EQ(frames[0]->channel, Channel::kInclinometer);
    EXPECT_EQ(frames[1]->channel, Channel::kInclinometerAccel);
    const double gap = frames[1]->measurement->t_r - frames[0]->measurement->t_r;
    EXPECT_GE(gap, c.inclinometer.accel.delay_min - 1e-9);
    EXPECT_LE(gap, c.inclinometer.accel.delay_max + 1e-9);
  }
}

TEST(Timing, GatewayRaceDeliversPreviousFrameOfSameId)
{
  for (const auto mode : {GatewayParams::RaceMode::kNone, GatewayParams::RaceMode::kRandom}) {
    SimConfig c = defaults();
    GatewayParams::Race race;
    race.mode = mode;
    race.probability = 1.0;
    c.comm.gateway.setRace(race);
    Simulation sim(c);
    Recorder rec;
    sim.setSink(&rec);
    sim.runUntil(3.0);
    std::map<Channel, uint64_t> previous;  // channel -> id of the previous triggering frame
    std::size_t checked = 0;
    for (const auto& t : rec.timings) {
      if (!t.fresh || isMotor(t.channel)) continue;
      if (mode == GatewayParams::RaceMode::kNone) {
        EXPECT_FALSE(t.payload_stale);
        EXPECT_EQ(t.measurement->id, t.trigger_id);
      } else if (previous.count(t.channel)) {
        EXPECT_TRUE(t.payload_stale);
        EXPECT_EQ(t.measurement->id, previous[t.channel]);
        // IMU: one loop (20 ms) older than the timestamp suggests.
        if (t.channel == Channel::kGyro) {
          EXPECT_GT(t.stamp - t.measurement->t_s, 0.019);
        }
        ++checked;
      }
      previous[t.channel] = t.trigger_id;
    }
    if (mode == GatewayParams::RaceMode::kRandom) {
      EXPECT_GT(checked, 100u);
    }
  }
}

// Motors: encoder TPDO at ~10 Hz, node 2 at a fixed phase after node 1; currents and voltages
// keep arriving at standstill and every TPDO triggers a combined status.
TEST(Timing, MotorTpdoRatesAndOffset)
{
  SimConfig c = defaults();
  c.comm.gateway.setRace({GatewayParams::RaceMode::kNone});
  // Node 2 (the left motor in the defaults) relative to node 1: one recording showed ~9 ms; the
  // default draws it per run.
  c.motors[kLeft].phase = 0.009;
  c.motors[kLeft].random_phase = 0.0;
  c.command = {{1.0, 0.0, 0.0}, {5.0, 0.2, 0.0}, {10.0, 0.0, 0.0}};
  Simulation sim(c);
  Recorder rec;
  sim.setSink(&rec);
  sim.runUntil(16.0);
  std::map<Channel, std::vector<double>> sent;  // send decision times per TPDO
  for (const auto& t : rec.timings) {
    if (t.fresh) sent[t.channel].push_back(t.measurement->t_r);
  }
  auto countIn = [&](Channel ch, double t0, double t1) {
    return std::count_if(sent[ch].begin(), sent[ch].end(), [&](double t) { return t >= t0 && t < t1; });
  };
  // Driving 2..5 s: encoder at ~10 Hz on both sides.
  EXPECT_NEAR(countIn(Channel::kMotorEncoderL, 2.0, 5.0), 30, 2);
  EXPECT_NEAR(countIn(Channel::kMotorEncoderR, 2.0, 5.0), 30, 2);
  // Stopped 12..16 s: encoder reports continue. Clock jitter can defer an expired
  // event timer by one 100 ms check, so the rate can range from ~5 to ~10 Hz.
  for (const auto channel : {Channel::kMotorEncoderL, Channel::kMotorEncoderR}) {
    EXPECT_GE(countIn(channel, 12.0, 16.0), 19);
    EXPECT_LE(countIn(channel, 12.0, 16.0), 42);
  }
  EXPECT_NEAR(countIn(Channel::kMotorCurrentL, 12.0, 16.0), 40, 2);
  EXPECT_NEAR(countIn(Channel::kMotorVoltageR, 12.0, 16.0), 40, 2);
  // Every motor TPDO produced one combined status.
  std::size_t motor_frames = 0;
  for (const auto& [ch, v] : sent) {
    if (isMotor(ch)) motor_frames += v.size();
  }
  EXPECT_EQ(rec.motor.size(), motor_frames);

  // Node 2 (left) encoder TPDO ~9 ms after node 1 (right) while driving.
  const auto& n1 = sent[Channel::kMotorEncoderR];
  const auto& n2 = sent[Channel::kMotorEncoderL];
  std::size_t matched = 0;
  for (double t1 : n1) {
    if (t1 < 2.0 || t1 > 5.0) continue;
    const auto it = std::lower_bound(n2.begin(), n2.end(), t1);
    if (it != n2.end() && *it - t1 < 0.05) {
      EXPECT_NEAR(*it - t1, 0.009, 0.001);
      ++matched;
    }
  }
  EXPECT_GT(matched, 25u);
}

TEST(Timing, ArrivalAndBatchStampsUseTheSameTruncation)
{
  for (auto mode : {GatewayParams::StampMode::kArrival, GatewayParams::StampMode::kBatch}) {
    SimConfig c = defaults();
    c.comm.gateway.stamp_mode = mode;
    c.comm.gateway.clock = ClockParams{};  // gateway local time = true time
    const double res = c.comm.gateway.timestamp_resolution;
    ASSERT_GT(res, 0.0);
    Simulation sim(c);
    Recorder rec;
    sim.setSink(&rec);
    sim.runUntil(2.0);
    ASSERT_GT(rec.timings.size(), 100u);
    for (const auto& t : rec.timings) {
      // Truncated, never rounded up: the stamp is at most one resolution step before t_stamp.
      EXPECT_LE(t.stamp, t.t_stamp + 1e-12);
      EXPECT_GT(t.stamp, t.t_stamp - res - 1e-12);
      EXPECT_NEAR(std::remainder(t.stamp, res), 0.0, 1e-9);
    }
  }
}

TEST(CanBus, FrameDurationAndArbitration)
{
  EventQueue q;
  CanBusParams p;
  p.bitrate = 500000.0;
  p.stuffing = CanBusParams::Stuffing::kNone;
  std::vector<uint32_t> order;
  std::vector<double> ends;
  CanBus bus(p, q, makeRng(1, 1), [&](const CanFrame& f, double, double t_end) {
    order.push_back(f.id);
    ends.push_back(t_end);
  });
  EXPECT_DOUBLE_EQ(bus.frameDuration(8), 111.0 / 500000.0);

  // Queued at the same instant in "wrong" order: the lower identifier wins arbitration.
  q.schedule(0.0, priority::kDevice, [&]() {
    bus.enqueue(CanFrame{0x300, 8, 0.0, nullptr}, 0.0);
    bus.enqueue(CanFrame{0x100, 8, 0.0, nullptr}, 0.0);
  });
  double t = 0.0;
  while (!q.empty()) q.pop(&t)();
  ASSERT_EQ(order.size(), 2u);
  EXPECT_EQ(order[0], 0x100u);
  EXPECT_EQ(order[1], 0x300u);
  EXPECT_NEAR(ends[1], 2 * 111.0 / 500000.0, 1e-12);
}

TEST(Clock, DriftAndOffset)
{
  DeviceClock clk(ClockParams{0.001, 100.0, 0.0});
  EXPECT_NEAR(clk.trueTime(clk.localTime(12.345)), 12.345, 1e-12);
  // 1 kHz schedule on a +100 ppm clock: 1000 local ticks take slightly less than 1 s.
  Rng rng = makeRng(1, 2);
  PeriodicSchedule s(clk, 1e-3, 0.0, 0.0);
  const double t0 = s.next(rng);
  double t1 = t0;
  for (int i = 0; i < 1000; ++i) t1 = s.next(rng);
  EXPECT_NEAR(t1 - t0, 1.0 / (1.0 + 100e-6), 1e-9);
  EXPECT_GE(t0, 0.0);
}
