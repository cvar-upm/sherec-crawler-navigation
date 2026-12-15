// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Sanity checks of the physics against simple analytic cases.

#include <cmath>

#include <gtest/gtest.h>

#include "crawler_sim_core/engine/simulation.hpp"

using namespace crawler_sim;

namespace
{

/// Minimal config: one plate, no patches, sensors off (physics only).
SimConfig physicsOnly(double inclination_deg, double yaw_deg)
{
  SimConfig c;
  c.inclination_deg = inclination_deg;
  c.initial_yaw = yaw_deg * kDegToRad;
  c.imu.enabled = false;
  c.inclinometer.enabled = false;
  c.motors[0].enabled = false;
  c.motors[1].enabled = false;
  c.comm.bus.background.clear();
  c.truth_rate = 0.0;
  return c;
}

struct SlipRecorder : SimulationSink
{
  void onState(const StateTruth& s) override
  {
    for (int i = 0; i < 2; ++i) track_slip[i] = track_slip[i] || s.labels.track_slip[i];
    sliding = sliding || s.labels.sliding;
  }
  bool track_slip[2]{false, false};
  bool sliding{false};
};

}  // namespace

TEST(Dynamics, FloorStraightLineTracksCommand)
{
  SimConfig c = physicsOnly(0.0, 0.0);
  c.command = {{5.0, 0.2, 0.0}};
  Simulation sim(c);
  sim.runUntil(5.0);
  const TruthSnapshot s = sim.snapshot();
  EXPECT_NEAR(s.u, 0.2, 0.004);
  EXPECT_NEAR(s.v, 0.0, 1e-4);
  EXPECT_NEAR(s.r, 0.0, 1e-4);
  EXPECT_NEAR(s.y, 0.0, 1e-3);
  // Ramp at 2 m/s^2 takes 0.1 s, so ~0.01 m are lost against an instantaneous start.
  EXPECT_NEAR(s.x, 0.2 * 5.0 - 0.01, 0.03);
  // Little slip at constant speed on dry steel.
  EXPECT_LT(std::abs(s.diag.side[kLeft].slip_velocity), 0.005);
}

TEST(Dynamics, FloorTurnInPlaceSkidSteers)
{
  SimConfig c = physicsOnly(0.0, 0.0);
  c.command = {{4.0, 0.0, 0.5}};
  Simulation sim(c);
  sim.runUntil(4.0);
  const TruthSnapshot s = sim.snapshot();
  // Skid steering: the body turns, but slower than the no-slip kinematic rate because the
  // track ends have to slide sideways.
  EXPECT_GT(s.r, 0.25);
  EXPECT_LE(s.r, 0.5 + 1e-3);
  EXPECT_LT(std::hypot(s.x, s.y), 0.01);
}

TEST(Dynamics, WallTurnInPlaceNeedsEnoughAdhesion)
{
  // Friction budget on a vertical wall: gravity and turning resistance compete for mu * N.
  for (double adhesion : {400.0, 800.0}) {
    SimConfig c = physicsOnly(90.0, 90.0);
    c.contact_base.adhesion_scale = adhesion / c.crawler.contact.adhesion_force;
    c.command = {{1.0, 0.0, 0.0}, {4.0, 0.0, 0.5}};
    Simulation sim(c);
    sim.runUntil(5.0);
    const TruthSnapshot s = sim.snapshot();
    if (adhesion < 500.0) {
      // Too weak: the uphill track slips, the robot pivots on the downhill track and creeps down.
      EXPECT_LT(std::abs(s.r), 0.02);
      EXPECT_LT(s.u, -0.05);
    } else {
      EXPECT_GT(s.r, 0.25);
      EXPECT_GT(wrapAngle(s.psi) - kPi / 2.0, 0.8);
    }
  }
}

TEST(Dynamics, VerticalWallHoldsWhenFrictionSuffices)
{
  SimConfig c = physicsOnly(90.0, 90.0);
  // mu_s * N = 0.7 * 220 N = 154 N > m g = 147 N  -> must stick.
  c.contact_base.adhesion_scale = 220.0 / c.crawler.contact.adhesion_force;
  Simulation sim(c);
  sim.runUntil(3.0);
  const TruthSnapshot s = sim.snapshot();
  EXPECT_LT(std::abs(s.y), 0.005);  // only bristle (pre-sliding) deflection
  EXPECT_LT(std::hypot(s.u, s.v), 1e-4);
}

TEST(Dynamics, VerticalWallSlidesWithKineticFrictionAcceleration)
{
  SimConfig c = physicsOnly(90.0, 90.0);
  const double adhesion = 160.0;  // [N], mu_s * N = 112 N < m g
  c.events = {ScenarioEvent{1.0, adhesion / c.crawler.contact.adhesion_force, {}, {}, {}}};
  Simulation sim(c);
  SlipRecorder rec;
  sim.setSink(&rec);
  sim.runUntil(1.3);
  const double u0 = sim.snapshot().u;
  sim.runUntil(1.6);
  const TruthSnapshot s = sim.snapshot();
  // Robot faces up; it slides backwards with a = g - mu_k * N / m.
  const double expected = -(c.crawler.gravity - 0.5 * adhesion / c.crawler.body.mass);
  EXPECT_NEAR((s.u - u0) / 0.3, expected, 0.05 * std::abs(expected));
  EXPECT_LT(s.y, -0.1);
  // Motors hold position: the encoders would see (almost) nothing.
  EXPECT_LT(std::abs(s.diag.side[kLeft].track_speed), 0.01);
  EXPECT_TRUE(sim.labels(s).sliding);
}

TEST(Dynamics, ZeroFrictionFallsFreelyWithoutBlowingUp)
{
  // Friction off on a wall: no tangential force, so the robot falls with g. The bristle
  // dynamics are then far too fast for the RK4 step and used to diverge to NaN.
  SimConfig c = physicsOnly(90.0, 90.0);
  Simulation sim(c);
  sim.runUntil(1.0);
  sim.setMuScale(0.0);
  sim.runUntil(1.2);
  const double u0 = sim.snapshot().u;
  sim.runUntil(2.0);
  const TruthSnapshot s = sim.snapshot();
  ASSERT_TRUE(std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.psi));
  EXPECT_NEAR((s.u - u0) / 0.8, -c.crawler.gravity, 0.02 * c.crawler.gravity);
  EXPECT_FALSE(sim.labels(s).detached);
}

TEST(Dynamics, NoAdhesionDetachesAndStaysFinite)
{
  SimConfig c = physicsOnly(90.0, 90.0);
  Simulation sim(c);
  sim.runUntil(1.0);
  sim.setAdhesionScale(0.0);
  sim.runUntil(11.0);  // ~100 m/s after 10 s of free fall
  const TruthSnapshot s = sim.snapshot();
  ASSERT_TRUE(std::isfinite(s.x) && std::isfinite(s.y) && std::isfinite(s.psi));
  EXPECT_TRUE(sim.labels(s).detached);
  EXPECT_LT(s.u, -90.0);
}

TEST(Dynamics, InclinedPlaneBreakawayMatchesCoulombLimit)
{
  // On a slope of angle a with adhesion F: the robot slides iff m g sin a > mu_s (F + m g cos a).
  for (double incl : {45.0, 60.0, 90.0}) {
    const double m = 15.0, g = 9.81, mu_s = 0.7;
    const double a = incl * kDegToRad;
    const double f_crit = (m * g * std::sin(a)) / mu_s - m * g * std::cos(a);  // adhesion at the limit
    for (double margin : {0.85, 1.15}) {
      SimConfig c = physicsOnly(incl, 90.0);
      const double scale = std::max(0.0, margin * f_crit / c.crawler.contact.adhesion_force);
      c.contact_base.adhesion_scale = scale;
      Simulation sim(c);
      sim.runUntil(2.0);
      const double slid = std::abs(sim.snapshot().y);
      if (margin < 1.0) {
        EXPECT_GT(slid, 0.05) << "incl " << incl << " should slide";
      } else {
        EXPECT_LT(slid, 0.005) << "incl " << incl << " should hold";
      }
    }
  }
}

TEST(Dynamics, LateralFrictionRatioLimitsTheSidewaysHold)
{
  // Facing sideways on a wall, gravity acts across the tracks: mu_s * N = 1.2 m g holds with isotropic
  // friction, but not with half the friction sideways.
  for (double lateral : {1.0, 0.5}) {
    SimConfig c = physicsOnly(90.0, 0.0);
    c.crawler.contact.lateral_friction_ratio = lateral;
    c.contact_base.adhesion_scale = 1.2 * 15.0 * 9.81 / 0.7 / c.crawler.contact.adhesion_force;
    Simulation sim(c);
    sim.runUntil(2.0);
    const double slid = std::abs(sim.snapshot().y);
    if (lateral < 1.0) {
      EXPECT_GT(slid, 0.05);
    } else {
      EXPECT_LT(slid, 0.005);
    }
  }
}

TEST(Dynamics, BristlesRelaxEnteringALowFrictionPatch)
{
  // Climbing onto a patch where mu_s * N < m g under the whole track: the deflected bristles cannot keep
  // holding the robot (they did at zero relative speed with gearbox losses).
  SimConfig c = physicsOnly(90.0, 90.0);
  c.crawler.motor.gear_efficiency = 0.73;
  c.contact_base.adhesion_scale = 800.0 / c.crawler.contact.adhesion_force;
  ContactPatch band;
  band.center = Vec2(0.0, 1.5);
  band.size = Vec2(1.0, 1.6);  // y 0.7 .. 2.3
  band.props.mu_static = 0.14;  // * 800 N = 112 N < 147 N
  band.props.mu_kinetic = 0.1;
  c.patches = {band};
  c.command = {{1.0, 0.0, 0.0}, {6.0, 0.3, 0.0}};
  Simulation sim(c);
  sim.runUntil(7.0);
  EXPECT_LT(sim.snapshot().y, 1.0);  // stuck or sliding back, not climbing through
}

TEST(ContactMap, PatchEdgesBlendLinearly)
{
  ContactProperties base;
  ContactMap map(base);
  ContactPatch wet;
  wet.center = Vec2(0.0, 1.0);
  wet.size = Vec2(1.0, 0.6);  // y 0.7 .. 1.3
  wet.props.mu_static = 0.1;
  map.patches() = {wet};
  EXPECT_DOUBLE_EQ(map.at(Vec2(0.0, 0.71)).mu_static, 0.1);  // sharp
  EXPECT_DOUBLE_EQ(map.at(Vec2(0.0, 0.69)).mu_static, base.mu_static);
  map.patches()[0].edge = 0.1;
  EXPECT_NEAR(map.at(Vec2(0.0, 0.7)).mu_static, 0.5 * (0.1 + base.mu_static), 1e-12);  // half way on the boundary
  EXPECT_DOUBLE_EQ(map.at(Vec2(0.0, 0.76)).mu_static, 0.1);
  EXPECT_DOUBLE_EQ(map.at(Vec2(0.0, 0.64)).mu_static, base.mu_static);
}

TEST(Dynamics, LowFrictionPatchCausesSingleTrackSlip)
{
  SimConfig c = loadConfig({CRAWLER_SIM_CONFIG_DIR "/default.yaml", CRAWLER_SIM_CONFIG_DIR "/scenarios/wet_patch.yaml"});
  c.truth_rate = 200.0;
  Simulation sim(c);
  sim.runUntil(5.7);  // on the strip, about to turn
  // Record only the turn: climbing onto the strip gives a brief transient slip on both tracks.
  SlipRecorder rec;
  sim.setSink(&rec);
  const double yaw0 = sim.snapshot().psi;
  sim.runUntil(8.0);
  const TruthSnapshot s = sim.snapshot();
  EXPECT_TRUE(rec.track_slip[kLeft]);
  EXPECT_FALSE(rec.track_slip[kRight]);
  // Turn commanded (tracks counter-rotate), but the body does not rotate.
  EXPECT_LT(s.diag.side[kLeft].track_speed * s.diag.side[kRight].track_speed, 0.0);
  EXPECT_LT(std::abs(s.psi - yaw0), 0.05);
}

TEST(Dynamics, ImuSeesGravityOnWall)
{
  SimConfig c = physicsOnly(90.0, 90.0);
  Simulation sim(c);
  sim.runUntil(1.0);
  const TruthSnapshot s = sim.snapshot();
  Mounting m;
  const Vec3 f = accelTruth(s, m);
  // Facing up a vertical wall: specific force (+g) along body +x.
  EXPECT_NEAR(f.x(), c.crawler.gravity, 1e-3);
  EXPECT_NEAR(f.y(), 0.0, 1e-3);
  EXPECT_NEAR(f.z(), 0.0, 1e-3);
  const Vec3 angles = anglesFromSpecificForce(f);
  EXPECT_NEAR(angles.x(), kPi / 2.0, 1e-3);  // x axis points straight up
  EXPECT_NEAR(angles.y(), 0.0, 1e-3);
  EXPECT_NEAR(angles.z(), 0.0, 1e-3);
}

TEST(Inclinometer, AnglesAreArcsinesOfTheDirection)
{
  const Vec3 f(3.0, -4.0, 12.0);  // |f| = 13
  const Vec3 a = anglesFromSpecificForce(f);
  EXPECT_NEAR(std::sin(a.x()), 3.0 / 13.0, 1e-12);
  EXPECT_NEAR(std::sin(a.y()), -4.0 / 13.0, 1e-12);
  EXPECT_NEAR(std::sin(a.z()), 12.0 / 13.0, 1e-12);
}

TEST(Inclinometer, BothFramesComeFromTheSameNoisySample)
{
  // At rest, x axis up (robot facing up a wall). Parameters as in default.yaml.
  InclinometerModel::Params p;
  p.filter_tau = 0.0;
  p.include_linear_accel = false;
  p.accel_noise.noise_std = 3.7e-3;
  p.scale = 0.9967;
  p.angle_resolution = 9.5874e-5;
  p.accel_resolution = 3.2689e-3;
  Rng rng(7);
  InclinometerModel model(p, rng);

  TruthSnapshot s;
  s.gravity_body = Vec3(-9.81, 0.0, 0.0);
  model.update(s);

  const int n = 20000;
  double sum_norm = 0.0, sum_az = 0.0, sum_az2 = 0.0, max_mismatch = 0.0;
  for (int i = 0; i < n; ++i) {
    const InclinometerModel::Output out = model.measure(0.05 * i, rng);
    sum_norm += out.accel.norm();
    sum_az += out.angles.z();
    sum_az2 += out.angles.z() * out.angles.z();
    // The angles and the acceleration describe the same direction (up to quantisation).
    const Vec3 from_angles(std::sin(out.angles.x()), std::sin(out.angles.y()), std::sin(out.angles.z()));
    const double mismatch = (from_angles.normalized() - out.accel.normalized()).norm();
    max_mismatch = std::max(max_mismatch, mismatch);
  }
  const double mean_az = sum_az / n;
  const double std_az = std::sqrt(sum_az2 / n - mean_az * mean_az);

  EXPECT_NEAR(sum_norm / n, 9.81 * 0.9967, 2e-3);         // recordings: 9.778
  EXPECT_NEAR(std_az, 3.7e-3 / 9.778, 0.05 * 3.7e-3 / 9.778);  // ~0.38 mrad, as recorded
  EXPECT_LT(max_mismatch, 1.0e-3);                         // < 3 accel LSB of direction
}

TEST(Motor, GearEfficiencyLosesPowerInBothDirections)
{
  MotorParams m;
  const double tau = m.sprocket_radius / m.gear_ratio * 100.0;  // 100 N on the track
  EXPECT_DOUBLE_EQ(m.loadTorque(100.0, 50.0), tau);              // eta = 1: no losses
  m.gear_efficiency = 0.7;
  EXPECT_NEAR(m.loadTorque(100.0, 50.0), tau / 0.7, 1e-9);       // driving the load
  EXPECT_NEAR(m.loadTorque(100.0, -50.0), tau * 0.7, 1e-9);      // back-driven
  EXPECT_DOUBLE_EQ(m.loadTorque(100.0, 0.0), tau);               // standing: the load itself
  EXPECT_GT(m.loadTorque(100.0, 0.1), tau);                      // continuous through standstill
  EXPECT_LT(m.loadTorque(100.0, 0.1), m.loadTorque(100.0, 1.0));
}

TEST(Encoder, HeldSpeedLagsByTheTimeSinceItsUpdate)
{
  // 1 kHz samples, 100 ms window updated every 100 ms (first at 30 ms), speed ramping 0 -> 60 rpm/s.
  EncoderModel::Params p;
  p.counts_per_rev = 16384.0;
  p.velocity_window = 100;
  p.velocity_period = 0.1;
  p.velocity_phase = 0.03;
  p.temperature_noise = 0.0;
  p.rpm_resolution = 0.0;
  EncoderModel encoder(p);
  Rng rng(1);
  const double rate = 2.0 * kPi;  // shaft acceleration [rad/s^2]: 60 rpm/s
  for (int i = 0; i <= 1000; ++i) {
    const double t = 1e-3 * i;
    const EncoderModel::Reading r = encoder.sample(t, 0.5 * rate * t * t, rng);
    // Last update at 30 ms + k 100 ms: the mean speed of the 100 ms before it (one count: 0.04 rpm).
    const double since = std::fmod(t - 0.03, 0.1);
    if (t > 0.135 && since > 0.002 && since < 0.098) {
      EXPECT_NEAR(r.rpm, 60.0 * (t - since - 0.05), 0.1) << t;
    }
  }
  // Without a period: every sample.
  p.velocity_period = 0.0;
  EncoderModel every(p);
  EncoderModel::Reading r;
  for (int i = 0; i <= 1000; ++i) r = every.sample(1e-3 * i, 0.5 * rate * 1e-6 * i * i, rng);
  EXPECT_NEAR(r.rpm, 60.0 * 0.95, 0.1);
}

TEST(Vibration, ZeroWhenDisabledOrStanding)
{
  VibrationSource::Params p;
  p.gain = 3.0;
  VibrationSource off(p, Rng(1));  // enabled = false
  EXPECT_EQ(off.sample(0.1, 0.2), Vec3::Zero());

  p.enabled = true;
  VibrationSource on(p, Rng(1));
  EXPECT_EQ(on.sample(0.1, 0.0), Vec3::Zero());
  const Vec3 a = on.sample(0.2, 0.1);
  EXPECT_EQ(on.sample(0.2, 0.1), a);  // same instant, same vibration (seen by every sensor)
}

TEST(Vibration, OrnsteinUhlenbeckStatistics)
{
  VibrationSource::Params p;
  p.enabled = true;
  p.gain = 3.0;
  p.axis_scale = Vec3(1.0, 1.0, 0.5);
  p.tau = 3e-3;
  VibrationSource v(p, Rng(3));
  const double speed = 0.1, sigma = 0.3;  // gain * speed

  // Irregular query times (1 and 4 ms alternating) must not change the stationary variance.
  const int n = 200000;
  double t = 0.0, sx = 0.0, sxx = 0.0, sz = 0.0, szz = 0.0, lag = 0.0, prev = 0.0;
  int nlag = 0;
  for (int i = 0; i < n; ++i) {
    const bool short_step = (i % 2 == 0);
    t += short_step ? 1e-3 : 4e-3;
    const Vec3 a = v.sample(t, speed);
    sx += a.x(); sxx += a.x() * a.x(); sz += a.z(); szz += a.z() * a.z();
    if (short_step && i > 0) { lag += a.x() * prev; ++nlag; }  // pairs 4 ms -> 1 ms apart
    prev = a.x();
  }
  const double var_x = sxx / n - (sx / n) * (sx / n);
  EXPECT_NEAR(std::sqrt(var_x), sigma, 0.02 * sigma);
  EXPECT_NEAR(std::sqrt(szz / n), 0.5 * sigma, 0.02 * 0.5 * sigma);
  // Autocorrelation after 1 ms: exp(-1/3).
  EXPECT_NEAR(lag / nlag / var_x, std::exp(-1.0 / 3.0), 0.02);
}

TEST(Mounting, DefaultConfigReproducesTheRecordingsAtRest)
{
  // Robot at rest facing up a wall: specific force +g along body x.
  const SimConfig c = loadConfig({CRAWLER_SIM_CONFIG_DIR "/default.yaml"});
  TruthSnapshot s;
  s.gravity_body = Vec3(-c.crawler.gravity, 0.0, 0.0);

  // Recordings: IMU (-9.74, -0.03, 0.15), up = -x_imu.
  const Vec3 f_imu = accelTruth(s, c.imu.mounting);
  EXPECT_NEAR(f_imu.x(), -c.crawler.gravity, 1e-9);
  EXPECT_NEAR(f_imu.y(), 0.0, 1e-9);
  EXPECT_NEAR(f_imu.z(), 0.0, 1e-9);

  // Recordings: inclinometer (-0.08, 9.78, 0.25), up = +y_incl.
  const Vec3 f_incl = accelTruth(s, c.inclinometer.model.mounting);
  EXPECT_NEAR(f_incl.x(), 0.0, 1e-9);
  EXPECT_NEAR(f_incl.y(), c.crawler.gravity, 1e-9);
  EXPECT_NEAR(f_incl.z(), 0.0, 1e-9);

  // Turning left (yaw > 0 about the outward normal) reads positive on gyro z, as m1+ m2+ does.
  s.r = 0.37;
  EXPECT_NEAR(gyroTruth(s, c.imu.mounting).z(), 0.37, 1e-12);
  // The wall normals: z_incl points into the wall.
  EXPECT_NEAR((c.inclinometer.model.mounting.R_BS * Vec3::UnitZ()).z(), -1.0, 1e-12);

  // The left motor (node 2) is mounted mirrored.
  EXPECT_TRUE(c.motors[kLeft].encoder.invert);
  EXPECT_FALSE(c.motors[kRight].encoder.invert);
}

TEST(Command, HeldProfileStandsStillAndRestartsOnRelease)
{
  SimConfig c = physicsOnly(0.0, 0.0);
  c.command = {{1.0, 0.0, 0.0}, {2.0, 0.2, 0.0}};  // pause 1 s, then drive
  Simulation sim(c);
  sim.holdProfile(true);
  sim.runUntil(5.0);
  EXPECT_NEAR(sim.snapshot().x, 0.0, 1e-4);

  // Released at t = 5 s: the profile starts over, so the 1 s pause comes first.
  sim.holdProfile(false);
  sim.runUntil(5.9);
  EXPECT_NEAR(sim.snapshot().x, 0.0, 1e-4);
  sim.runUntil(7.0);
  EXPECT_GT(sim.snapshot().x, 0.1);
}
