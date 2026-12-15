// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/slip_detector.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

const ce::MotorKinematics kKinematics{};  // B = 0.3 m
const double kSpeedPerRpm = 2.0 * kPi / 60.0 * kKinematics.sprocket_radius / kKinematics.gear_ratio;

// Facing up a vertical wall, at rest.
ce::PlanarHullState facingUp()
{
  ce::PlanarHullState state;
  state.mean = ce::StateVector::Zero();
  state.mean[ce::kYawHull] = 0.5 * kPi;
  state.mean[ce::kHullInclination] = 0.5 * kPi;
  return state;
}

ce::ManagedMeasurement gyro(double stamp, double yaw_rate)
{
  ce::ManagedMeasurement measurement;
  measurement.time.effective_stamp = stamp;
  measurement.payload = ce::GyroscopeMeasurement{stamp, yaw_rate, 1e-6};
  return measurement;
}

// A motor message with fresh encoder values on both sides [m/s of track speed].
ce::ManagedMeasurement encoders(double stamp, double left, double right)
{
  ce::ManagedMeasurement measurement;
  measurement.time.effective_stamp = stamp;
  ce::MotorEncoderMeasurement motor;
  motor.stamp = stamp;
  motor.left_rpm = left / kSpeedPerRpm;
  motor.right_rpm = right / kSpeedPerRpm;
  measurement.payload = motor;
  ce::MotorTelemetry telemetry;
  telemetry.left = {motor.left_rpm, 0.0, true, true, true, false, std::nullopt};
  telemetry.right = {motor.right_rpm, 0.0, true, true, true, false, std::nullopt};
  measurement.motor_telemetry = telemetry;
  return measurement;
}

ce::ManagedMeasurement specificForce(double stamp, double forward_acceleration, const ce::SpecificForceParameters& p)
{
  ce::ManagedMeasurement measurement;
  measurement.time.effective_stamp = stamp;
  // Facing up: gravity reads +g along body x.
  measurement.payload = ce::SpecificForceMeasurement{
    stamp, Eigen::Vector3d(p.gravity + forward_acceleration, 0.0, 0.0), 1.6e-5};
  return measurement;
}

ce::SlipEstimate estimate(ce::SlipDetector& detector, const ce::ManagedMeasurement& measurement,
                          const ce::PlanarHullState& state)
{
  detector.observe(measurement, state);
  return detector.estimate(measurement.stamp(), state);
}

}  // namespace

TEST(SlipDetector, ParsesTheYamlSection)
{
  const auto config = ce::parseSlipDetectorConfig(YAML::Load("{yaw_rate_enter: 0.2, accel_window: 0.4}"));
  EXPECT_DOUBLE_EQ(config.yaw_rate_enter, 0.2);
  EXPECT_DOUBLE_EQ(config.accel_window, 0.4);
  EXPECT_THROW(ce::parseSlipDetectorConfig(YAML::Load("{enabled: true}")), std::runtime_error);  // moved
  EXPECT_THROW(ce::parseSlipDetectorConfig(YAML::Load("{yaw_rate_entr: 0.2}")), std::runtime_error);
  EXPECT_THROW(ce::parseSlipDetectorConfig(YAML::Load("{yaw_rate_exit: 0.5}")), std::runtime_error);
}

TEST(SlipDetector, TurnTheGyroDoesNotSeeIsSlipOfTheUphillTrack)
{
  ce::SlipDetectorConfig config;
  ce::SlipDetector detector(config, kKinematics, ce::SpecificForceParameters{});
  const ce::PlanarHullState state = facingUp();

  // Turning right in place, gyro sees less: the uphill (left) track slips.
  double t = 0.0;
  ce::SlipEstimate slip;
  for (int i = 0; i < 6; ++i, t += 0.05) {
    detector.observe(gyro(t, -0.9), state);
    slip = estimate(detector, encoders(t, 0.3, -0.3), state);
  }
  // The left track slips with an unknown slip velocity; the right one does not slip.
  EXPECT_EQ(slip.source, ce::SlipSource::kGyroYaw);
  EXPECT_DOUBLE_EQ(slip.left_probability, ce::SlipDetector::kDetected);
  EXPECT_DOUBLE_EQ(slip.right_probability, ce::SlipDetector::kClear);
  EXPECT_DOUBLE_EQ(slip.left_velocity_mean, 0.0);
  EXPECT_DOUBLE_EQ(slip.left_velocity_variance, 100.0);  // unknown_slip_velocity_std 10 m/s
  EXPECT_DOUBLE_EQ(slip.right_velocity_variance, 0.0);
  EXPECT_NEAR(detector.status().yaw_residual, -1.1, 1e-9);

  // The gyro agrees again: the slip ends after yaw_exit_time.
  for (int i = 0; i < 6; ++i, t += 0.05) {
    detector.observe(gyro(t, -2.0), state);
    slip = estimate(detector, encoders(t, 0.3, -0.3), state);
  }
  EXPECT_FALSE(slip.anySlipping());
  EXPECT_EQ(slip.source, ce::SlipSource::kNone);
  EXPECT_DOUBLE_EQ(slip.left_velocity_variance, 0.0);
}

TEST(SlipDetector, OneSidedSpinWhileDrivingStraight)
{
  ce::SlipDetectorConfig config;
  ce::SlipDetector detector(config, kKinematics, ce::SpecificForceParameters{});
  const ce::PlanarHullState state = facingUp();

  // Both tracks at 0.3 m/s, but the robot turns towards the right: the right track spins.
  double t = 0.0;
  ce::SlipEstimate slip;
  for (int i = 0; i < 6; ++i, t += 0.05) {
    detector.observe(gyro(t, -0.5), state);
    slip = estimate(detector, encoders(t, 0.3, 0.3), state);
  }
  EXPECT_FALSE(slip.leftSlipping());
  EXPECT_TRUE(slip.rightSlipping());
}

TEST(SlipDetector, NoJudgementRightAfterASpeedChange)
{
  ce::SlipDetectorConfig config;
  ce::SlipDetector detector(config, kKinematics, ce::SpecificForceParameters{});
  const ce::PlanarHullState state = facingUp();

  // Accelerating: no judgement.
  double t = 0.0;
  for (int i = 0; i < 10; ++i, t += 0.05) {
    detector.observe(gyro(t, 0.0), state);
    const ce::SlipEstimate slip = estimate(detector, encoders(t, 0.05 * i, 0.03 * i), state);
    EXPECT_FALSE(slip.anySlipping());
    EXPECT_TRUE(std::isnan(detector.status().yaw_residual));
  }
}

TEST(SlipDetector, SlidingWithStandingTracksIsSeenByTheAccelerometer)
{
  ce::SlipDetectorConfig config;
  const ce::SpecificForceParameters parameters;
  ce::SlipDetector detector(config, kKinematics, parameters);
  const ce::PlanarHullState state = facingUp();

  // Parked: standing tracks, then the robot slides down at -2 m/s^2 for 0.6 s.
  ce::SlipEstimate slip;
  double t = 0.0;
  detector.observe(encoders(0.0, 0.0, 0.0), state);
  detector.observe(encoders(0.01, 0.0, 0.0), state);
  for (; t < 1.0; t += 0.05) {
    detector.observe(specificForce(t, 0.0, parameters), state);
    slip = estimate(detector, encoders(t + 0.001, 0.0, 0.0), state);
    EXPECT_FALSE(slip.anySlipping());
  }
  for (; t < 1.6; t += 0.05) {
    detector.observe(specificForce(t, -2.0, parameters), state);
    // Held speeds (no new TPDO), as the manager applies them at standstill.
    slip = detector.estimate(t + 0.001, state);
  }
  ASSERT_TRUE(slip.leftSlipping() && slip.rightSlipping());
  EXPECT_EQ(slip.source, ce::SlipSource::kAccelerometer);
  // Standing tracks, robot slides -1.2 m/s: slip velocity +1.2 m/s.
  EXPECT_NEAR(slip.left_velocity_mean, 1.2, 0.15);
  EXPECT_NEAR(slip.right_velocity_mean, 1.2, 0.15);
  EXPECT_GT(slip.left_velocity_variance, 0.0);
  EXPECT_LT(slip.left_velocity_variance, 0.1);

  // Stopped (no acceleration any more): the slip ends after accel_quiet_time.
  for (; t < 2.2; t += 0.05) {
    detector.observe(specificForce(t, 0.0, parameters), state);
    slip = detector.estimate(t + 0.001, state);
  }
  EXPECT_FALSE(slip.anySlipping());
}
