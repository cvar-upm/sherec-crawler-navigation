// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/math.hpp"

namespace ce = crawler_estimator;

TEST(ProcessModel, StationaryStateDoesNotMove)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  const ce::StateVector predicted =
    ce::ProcessModel::propagate(state, 1.0);

  EXPECT_TRUE(predicted.isApprox(state, 1e-12));
}

TEST(ProcessModel, MovesForwardAlongHullX)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kForwardVelocity] = 0.2;

  const ce::StateVector predicted =
    ce::ProcessModel::propagate(state, 5.0);

  EXPECT_NEAR(predicted[ce::kXHull], 1.0, 1e-12);
  EXPECT_NEAR(predicted[ce::kYHull], 0.0, 1e-12);
}

TEST(ProcessModel, MovesForwardAlongHullY)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kYawHull] =
    0.5 * ce::kPi;

  state[ce::kForwardVelocity] = 0.2;

  const ce::StateVector predicted =
    ce::ProcessModel::propagate(state, 5.0);

  EXPECT_NEAR(predicted[ce::kXHull], 0.0, 1e-12);
  EXPECT_NEAR(predicted[ce::kYHull], 1.0, 1e-12);
}

TEST(ProcessModel, IntegratesYawRate)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kYawRate] = 0.5;

  const ce::StateVector predicted =
    ce::ProcessModel::propagate(state, 2.0);

  EXPECT_NEAR(predicted[ce::kYawHull], 1.0, 1e-12);
}

TEST(ProcessModel, KeepsInclinationConstant)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kHullInclination] = 1.2;

  const ce::StateVector predicted =
    ce::ProcessModel::propagate(state, 10.0);

  EXPECT_NEAR(
    predicted[ce::kHullInclination],
    1.2,
    1e-12);
}

TEST(ProcessModel, JacobianMatchesFiniteDifference)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kYawHull] = 0.7;
  state[ce::kForwardVelocity] = 0.3;
  state[ce::kYawRate] = -0.2;
  state[ce::kHullInclination] = 1.1;

  constexpr double dt = 0.01;
  constexpr double epsilon = 1e-7;

  const ce::StateCovariance analytic =
    ce::ProcessModel::jacobian(state, dt);

  ce::StateCovariance numerical;

  for (int column = 0;
       column < static_cast<int>(ce::kStateSize);
       ++column)
  {
    ce::StateVector plus = state;
    ce::StateVector minus = state;

    plus[column] += epsilon;
    minus[column] -= epsilon;

    const ce::StateVector y_plus =
      ce::ProcessModel::propagate(plus, dt);

    const ce::StateVector y_minus =
      ce::ProcessModel::propagate(minus, dt);

    numerical.col(column) =
      (y_plus - y_minus) / (2.0 * epsilon);
  }

  EXPECT_TRUE(analytic.isApprox(numerical, 1e-7))
    << "Analytic:\n"
    << analytic
    << "\nNumerical:\n"
    << numerical;
}

TEST(PlanarHullEkf, PredictsMeanAndCovariance)
{
  ce::ProcessNoise noise;
  noise.forward_jerk_std = 5.0;
  noise.yaw_acceleration_std = 0.1;

  ce::PlanarHullEkf ekf(noise);

  ce::StateVector mean =
    ce::StateVector::Zero();

  mean[ce::kForwardVelocity] = 0.5;

  ce::StateCovariance covariance =
    0.01 * ce::StateCovariance::Identity();

  ekf.reset(10.0, mean, covariance);
  ekf.predict(12.0);

  EXPECT_NEAR(
    ekf.state().mean[ce::kXHull],
    1.0,
    1e-12);

  EXPECT_DOUBLE_EQ(
    ekf.state().stamp,
    12.0);

  EXPECT_GT(
    ekf.state().covariance.trace(),
    covariance.trace());

  EXPECT_TRUE(
    ekf.state().covariance.isApprox(
      ekf.state().covariance.transpose(),
      1e-12));
}

TEST(PlanarHullEkf, RejectsBackwardTime)
{
  ce::PlanarHullEkf ekf;

  ekf.reset(
    10.0,
    ce::StateVector::Zero(),
    ce::StateCovariance::Identity());

  EXPECT_THROW(
    ekf.predict(9.0),
    std::invalid_argument);
}
TEST(ProcessModel, AccelerationIntegratesIntoVelocity)
{
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kForwardVelocity] = 0.1;
  state[ce::kForwardAcceleration] = 2.0;
  const ce::StateVector predicted = ce::ProcessModel::propagate(state, 0.05);
  EXPECT_NEAR(predicted[ce::kForwardVelocity], 0.2, 1e-12);
  EXPECT_NEAR(predicted[ce::kForwardAcceleration], 2.0, 1e-12);  // random walk: constant mean
}

TEST(ProcessModel, NoiseDoesNotDependOnTheStepSize)
{
  // One step or 100 steps over 1 s: same uncertainty.
  ce::ProcessNoise noise;
  noise.forward_jerk_std = 10.0;
  noise.yaw_acceleration_std = 0.5;
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kYawHull] = 0.3;

  ce::PlanarHullEkf one(noise);
  ce::PlanarHullEkf many(noise);
  one.reset(0.0, mean, ce::StateCovariance::Zero());
  many.reset(0.0, mean, ce::StateCovariance::Zero());
  one.predict(1.0);
  for (int i = 1; i <= 100; ++i) many.predict(0.01 * i);

  const ce::StateCovariance& P1 = one.state().covariance;
  const ce::StateCovariance& P100 = many.state().covariance;
  // Not the position (Euler steps).
  for (const int k : {ce::kForwardVelocity, ce::kForwardAcceleration, ce::kYawHull, ce::kYawRate,
                      ce::kGyroBiasZ, ce::kHullInclination}) {
    EXPECT_NEAR(P100(k, k), P1(k, k), 1e-9 * std::max(1.0, P1(k, k))) << "state " << k;
  }
  EXPECT_NEAR(P1(ce::kForwardAcceleration, ce::kForwardAcceleration), 100.0, 1e-9);  // q dt
  EXPECT_NEAR(P1(ce::kForwardVelocity, ce::kForwardVelocity), 100.0 / 3.0, 1e-9);   // q dt^3 / 3
}

TEST(ProcessModel, TurnSlideNoisePerTurnedAngleOnASlope)
{
  ce::ProcessNoise noise;
  noise.turn_slide_std = 0.1;
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kHullInclination] = 0.5 * ce::kPi;  // wall
  const ce::StateCovariance still = ce::ProcessModel::processNoise(mean, 1.0, noise);
  mean[ce::kYawRate] = 0.5;
  const ce::StateCovariance turning = ce::ProcessModel::processNoise(mean, 1.0, noise);
  EXPECT_NEAR(turning(ce::kXHull, ce::kXHull) - still(ce::kXHull, ce::kXHull), 0.1 * 0.1 * 0.5, 1e-12);
  EXPECT_NEAR(turning(ce::kYHull, ce::kYHull) - still(ce::kYHull, ce::kYHull), 0.1 * 0.1 * 0.5, 1e-12);
  EXPECT_NEAR(turning(ce::kXHull, ce::kYHull), still(ce::kXHull, ce::kYHull), 1e-12);
  // Floor: none.
  mean[ce::kHullInclination] = 0.0;
  const ce::StateCovariance floor = ce::ProcessModel::processNoise(mean, 1.0, noise);
  mean[ce::kYawRate] = 0.0;
  EXPECT_NEAR(floor(ce::kXHull, ce::kXHull), ce::ProcessModel::processNoise(mean, 1.0, noise)(ce::kXHull, ce::kXHull),
              1e-12);
}

TEST(ProcessModel, TurnSlideMovesDownhillPerTurnedAngle)
{
  const ce::TurnSlide slide{0.12, 0.05};
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kHullInclination] = 0.5 * ce::kPi;  // wall, y up
  state[ce::kYawRate] = -0.4;                   // either direction

  // Facing up: the along share, straight down.
  state[ce::kYawHull] = 0.5 * ce::kPi;
  ce::StateVector moved = ce::ProcessModel::propagate(state, 0.01, slide);
  EXPECT_NEAR(moved[ce::kXHull], 0.0, 1e-12);
  EXPECT_NEAR(moved[ce::kYHull], -0.12 * 0.4 * 0.01, 1e-12);
  // Facing sideways: the across share.
  state[ce::kYawHull] = ce::kPi;
  moved = ce::ProcessModel::propagate(state, 0.01, slide);
  EXPECT_NEAR(moved[ce::kXHull], 0.0, 1e-12);
  EXPECT_NEAR(moved[ce::kYHull], -0.05 * 0.4 * 0.01, 1e-12);
  // Diagonal: drifts towards the across direction.
  state[ce::kYawHull] = 0.25 * ce::kPi;
  moved = ce::ProcessModel::propagate(state, 0.01, slide);
  EXPECT_NEAR(moved[ce::kXHull], (0.05 - 0.12) * 0.5 * 0.4 * 0.01, 1e-12);
  EXPECT_NEAR(moved[ce::kYHull], -(0.12 + 0.05) * 0.5 * 0.4 * 0.01, 1e-12);
  EXPECT_NEAR(ce::ProcessModel::derivative(state, slide)[ce::kYHull], -(0.12 + 0.05) * 0.5 * 0.4, 1e-12);

  // Not without turning, not on the floor.
  state[ce::kYawRate] = 0.0;
  EXPECT_TRUE(ce::ProcessModel::propagate(state, 0.01, slide).isApprox(state, 1e-12));
  state[ce::kYawRate] = 0.4;
  state[ce::kHullInclination] = 0.0;
  EXPECT_NEAR(ce::ProcessModel::propagate(state, 0.01, slide)[ce::kYHull], 0.0, 1e-12);
}

TEST(ProcessModel, TurnSlideDeadbandStopsTheNoise)
{
  const ce::TurnSlide slide{0.12, 0.05, 0.01};
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kHullInclination] = 0.5 * ce::kPi;
  state[ce::kYawHull] = 0.5 * ce::kPi;
  state[ce::kYawRate] = 0.003;  // gyro noise
  EXPECT_LT(-ce::ProcessModel::derivative(state, slide)[ce::kYHull], 0.12 * 0.003 * 0.25);
  state[ce::kYawRate] = -0.5;  // turning: about |r| - r0
  EXPECT_NEAR(ce::ProcessModel::derivative(state, slide)[ce::kYHull], -0.12 * (0.5 - 0.01), 2e-5);
}

TEST(ProcessModel, TurnSlideJacobianMatchesNumerical)
{
  for (const double deadband : {0.0, 0.05}) {
    const ce::TurnSlide slide{0.12, 0.05, deadband};
    ce::StateVector state = ce::StateVector::Zero();
    state[ce::kYawHull] = 0.7;
    state[ce::kForwardVelocity] = 0.3;
    state[ce::kYawRate] = -0.2;
    state[ce::kHullInclination] = 1.1;
    constexpr double dt = 0.01;
    constexpr double epsilon = 1e-7;

    const ce::StateCovariance analytic = ce::ProcessModel::jacobian(state, dt, slide);
    ce::StateCovariance numerical;
    for (int column = 0; column < static_cast<int>(ce::kStateSize); ++column) {
      ce::StateVector plus = state;
      ce::StateVector minus = state;
      plus[column] += epsilon;
      minus[column] -= epsilon;
      numerical.col(column) = (ce::ProcessModel::propagate(plus, dt, slide) -
                               ce::ProcessModel::propagate(minus, dt, slide)) / (2.0 * epsilon);
    }
    EXPECT_TRUE(analytic.isApprox(numerical, 1e-7)) << "Analytic:\n" << analytic << "\nNumerical:\n" << numerical;
  }
}

TEST(ProcessModel, TurnSlideNoiseScale)
{
  ce::TurnSlide slide{0.12, 0.05};
  slide.noise_scale = 3.0;
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kHullInclination] = 0.5 * ce::kPi;
  state[ce::kYawRate] = 0.5;
  ce::ProcessNoise noise;
  noise.turn_slide_std = 0.1;
  const ce::StateCovariance still = ce::ProcessModel::processNoise(ce::StateVector::Zero(), 1.0, noise);
  EXPECT_NEAR(ce::ProcessModel::processNoise(state, 1.0, noise, slide)(ce::kXHull, ce::kXHull) - still(ce::kXHull, ce::kXHull),
              0.3 * 0.3 * 0.5, 1e-12);
}
