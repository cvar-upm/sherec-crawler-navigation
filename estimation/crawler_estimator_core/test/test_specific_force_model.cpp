// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/inclinometer_model.hpp"
#include "crawler_estimator_core/math.hpp"
#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/specific_force_model.hpp"

namespace ce = crawler_estimator;

namespace
{

ce::StateVector wallState(double yaw, double v = 0.0, double r = 0.0)
{
  ce::StateVector x = ce::StateVector::Zero();
  x[ce::kYawHull] = yaw;
  x[ce::kHullInclination] = 0.5 * ce::kPi;
  x[ce::kForwardVelocity] = v;
  x[ce::kYawRate] = r;
  return x;
}

}  // namespace

TEST(SpecificForceModel, AtRestIsGravityDirectionTimesG)
{
  const ce::SpecificForceModel model;
  for (const double inclination : {0.0, 0.7, 0.5 * ce::kPi, 2.6}) {
    for (const double yaw : {-2.0, 0.0, 0.5 * ce::kPi, 2.9}) {
      ce::StateVector x = ce::StateVector::Zero();
      x[ce::kYawHull] = yaw;
      x[ce::kHullInclination] = inclination;
      const Eigen::Vector3d expected = 9.778 * ce::InclinometerModel::predictMeasurement(x);
      EXPECT_NEAR((model.predictMeasurement(x) - expected).norm(), 0.0, 1e-12);
    }
  }
}

TEST(SpecificForceModel, CentripetalAccelerationPointsLeftInALeftTurn)
{
  const ce::SpecificForceModel model;
  const Eigen::Vector3d at_rest = model.predictMeasurement(wallState(0.5 * ce::kPi));
  const Eigen::Vector3d turning = model.predictMeasurement(wallState(0.5 * ce::kPi, 0.2, 0.5));
  EXPECT_NEAR(turning.y() - at_rest.y(), 0.2 * 0.5, 1e-12);
  EXPECT_NEAR(turning.x() - at_rest.x(), 0.0, 1e-12);
}

TEST(SpecificForceModel, JacobianMatchesNumericalDifferences)
{
  ce::SpecificForceParameters p;
  p.sensor_position = Eigen::Vector3d(0.12, -0.05, 0.06);
  const ce::SpecificForceModel model(p);
  ce::StateVector x = wallState(2.1, 0.15, -0.4);
  x[ce::kHullInclination] = 1.2;

  const ce::SpecificForceModel::MeasurementJacobian H = model.jacobian(x);
  const double h = 1e-6;
  for (int i = 0; i < static_cast<int>(ce::kStateSize); ++i) {
    ce::StateVector plus = x, minus = x;
    plus[i] += h;
    minus[i] -= h;
    const Eigen::Vector3d numeric = (model.predictMeasurement(plus) - model.predictMeasurement(minus)) / (2.0 * h);
    EXPECT_NEAR((H.col(i) - numeric).norm(), 0.0, 1e-6) << "column " << i;
  }
}

TEST(SpecificForceModel, FilteredJacobianMatchesNumericalDifferences)
{
  ce::SpecificForceParameters p;
  p.sensor_position = Eigen::Vector3d(0.12, -0.05, 0.06);
  p.filter_tau = 0.01;
  const ce::SpecificForceModel model(p);
  ce::StateVector x = wallState(2.1, 0.15, -0.4);
  x[ce::kHullInclination] = 1.2;
  x[ce::kForwardAcceleration] = 0.8;

  const ce::SpecificForceModel::MeasurementJacobian H = model.jacobian(x);
  const double h = 1e-6;
  for (int i = 0; i < static_cast<int>(ce::kStateSize); ++i) {
    ce::StateVector plus = x, minus = x;
    plus[i] += h;
    minus[i] -= h;
    const Eigen::Vector3d numeric = (model.predictMeasurement(plus) - model.predictMeasurement(minus)) / (2.0 * h);
    EXPECT_NEAR((H.col(i) - numeric).norm(), 0.0, 1e-6) << "column " << i;
  }
}

// The output of a first-order low pass while turning and accelerating on a wall.
TEST(SpecificForceModel, FilterTauFollowsTheLowPassedForce)
{
  ce::SpecificForceParameters p;
  p.sensor_position = Eigen::Vector3d(0.12, -0.05, 0.0);
  const ce::SpecificForceModel unfiltered(p);
  p.filter_tau = 0.01;
  const ce::SpecificForceModel filtered(p);

  ce::StateVector x = wallState(0.3, 0.1, 0.5);
  x[ce::kForwardAcceleration] = 0.5;
  const double dt = 1e-5;
  const double alpha = 1.0 - std::exp(-dt / p.filter_tau);
  Eigen::Vector3d output = unfiltered.predictMeasurement(x);
  for (int i = 0; i < 100000; ++i) {
    x = ce::ProcessModel::propagate(x, dt);
    output += alpha * (unfiltered.predictMeasurement(x) - output);
  }
  const double error = (filtered.predictMeasurement(x) - output).norm();
  const double error_without_filter = (unfiltered.predictMeasurement(x) - output).norm();
  EXPECT_GT(error_without_filter, 0.02);
  EXPECT_LT(error, 0.01 * error_without_filter);
}

TEST(SpecificForceModel, CovarianceGrowsWithTrackSpeed)
{
  ce::SpecificForceParameters p;
  p.vibration_gain = 3.0;
  p.half_track_separation = 0.15;
  const ce::SpecificForceModel model(p);
  ce::SpecificForceMeasurement m;
  m.variance = 1.6e-5;

  const Eigen::Matrix3d rest = model.measurementCovariance(wallState(0.0), m);
  EXPECT_NEAR(rest(0, 0), 1.6e-5, 1e-15);
  EXPECT_NEAR(rest(1, 1), 1.6e-5, 1e-15);

  // Straight at 0.08 m/s: vibration std 0.24 m/s^2 per axis.
  const Eigen::Matrix3d straight = model.measurementCovariance(wallState(0.0, 0.08), m);
  EXPECT_NEAR(straight(2, 2), 1.6e-5 + 0.24 * 0.24, 1e-12);

  // Turning in place at 0.8 rad/s: tracks at +-0.12 m/s.
  EXPECT_NEAR(model.meanTrackSpeed(wallState(0.0, 0.0, 0.8)), 0.12, 1e-12);
}

TEST(PlanarHullEkf, SpecificForceCorrectsYawOnAWall)
{
  ce::StateVector mean = wallState(95.0 * ce::kPi / 180.0);
  ce::StateCovariance P = 1e-6 * ce::StateCovariance::Identity();
  P(ce::kYawHull, ce::kYawHull) = std::pow(10.0 * ce::kPi / 180.0, 2);

  ce::PlanarHullEkf ekf;
  ekf.reset(0.0, mean, P);

  ce::SpecificForceMeasurement m;  // facing up at rest: +g along body x
  m.specific_force = Eigen::Vector3d(9.778, 0.0, 0.0);
  m.variance = 1.6e-5;
  EXPECT_TRUE(ekf.processSpecificForce(m));
  EXPECT_NEAR(ekf.state().yawHull(), 0.5 * ce::kPi, 2e-3);
}

TEST(PlanarHullEkf, SpecificForceGateRejectsSpikes)
{
  ce::StateCovariance P = 1e-6 * ce::StateCovariance::Identity();
  P(ce::kYawHull, ce::kYawHull) = 1e-4;
  ce::PlanarHullEkf ekf(ce::ProcessNoise{}, ce::MotorKinematics{}, ce::SpecificForceParameters{}, 16.27);
  ekf.reset(0.0, wallState(0.5 * ce::kPi), P);

  ce::SpecificForceMeasurement m;
  m.variance = 1.6e-5;
  m.specific_force = Eigen::Vector3d(9.778, 3.0, 0.0);  // 3 m/s^2 sideways at rest: a bump
  m.stamp = 0.01;
  EXPECT_FALSE(ekf.processSpecificForce(m));
  EXPECT_NEAR(ekf.state().yawHull(), 0.5 * ce::kPi, 1e-12);  // untouched

  m.specific_force = Eigen::Vector3d(9.778, 0.001, 0.0);
  m.stamp = 0.02;
  EXPECT_TRUE(ekf.processSpecificForce(m));
}

TEST(PlanarHullEkf, SpecificForceGateDoesNotLockTheFilterOut)
{
  // 20 deg off: gated, then applied after `patience` rejections.
  ce::StateCovariance P = 1e-6 * ce::StateCovariance::Identity();
  P(ce::kYawHull, ce::kYawHull) = 1e-5;
  // Nearly static process (no encoders, no gyro).
  ce::ProcessNoise noise;
  noise.forward_jerk_std = 0.5;
  noise.yaw_acceleration_std = 0.01;
  ce::PlanarHullEkf ekf(noise, ce::MotorKinematics{}, ce::SpecificForceParameters{}, 16.27, 3);
  ekf.reset(0.0, wallState(0.5 * ce::kPi + 20.0 * ce::kPi / 180.0), P);

  ce::SpecificForceMeasurement m;
  m.variance = 1.6e-5;
  m.specific_force = Eigen::Vector3d(9.778, 0.0, 0.0);  // truly facing up
  int rejected = 0;
  for (int i = 1; i <= 200; ++i) {
    m.stamp = 0.05 * i;
    if (!ekf.processSpecificForce(m)) ++rejected;
  }
  // At least `patience`, and only a few more (a pass while still converging restarts the count).
  EXPECT_GE(rejected, 3);
  EXPECT_LE(rejected, 12);
  EXPECT_NEAR(ekf.state().yawHull(), 0.5 * ce::kPi, 1.0 * ce::kPi / 180.0);
}

TEST(SpecificForceModel, ForwardAccelerationAddsAlongBodyX)
{
  const ce::SpecificForceModel model;
  ce::StateVector x = wallState(0.5 * ce::kPi);
  const Eigen::Vector3d rest = model.predictMeasurement(x);
  x[ce::kForwardAcceleration] = 1.5;
  const Eigen::Vector3d accelerating = model.predictMeasurement(x);
  EXPECT_NEAR(accelerating.x() - rest.x(), 1.5, 1e-12);
  EXPECT_NEAR((accelerating - rest).tail<2>().norm(), 0.0, 1e-12);
}

TEST(PlanarHullEkf, SpecificForceEstimatesForwardAcceleration)
{
  // Facing up, at rest in yaw, the sensor reads 1 m/s^2 more than g along body x for 1 s.
  ce::StateCovariance P = 1e-6 * ce::StateCovariance::Identity();
  P(ce::kForwardAcceleration, ce::kForwardAcceleration) = 1.0;
  ce::PlanarHullEkf ekf;
  ekf.reset(0.0, wallState(0.5 * ce::kPi), P);

  ce::SpecificForceMeasurement m;
  m.variance = 1.6e-5;
  m.specific_force = Eigen::Vector3d(9.778 + 1.0, 0.0, 0.0);
  for (int i = 1; i <= 20; ++i) {
    m.stamp = 0.05 * i;
    ekf.processSpecificForce(m);
  }
  EXPECT_NEAR(ekf.state().forwardAcceleration(), 1.0, 0.05);
  EXPECT_NEAR(ekf.state().forwardVelocity(), 1.0, 0.15);  // integrated over the second
  EXPECT_NEAR(ekf.state().yawHull(), 0.5 * ce::kPi, 1e-3);  // not mistaken for a tilt
}
