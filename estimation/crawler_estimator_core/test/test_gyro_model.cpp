// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <cmath>
#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/gyro_model.hpp"

namespace ce = crawler_estimator;

TEST(GyroscopeModel, PredictsYawRatePlusBias)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kYawRate] = 0.4;
  state[ce::kGyroBiasZ] = -0.1;

  EXPECT_NEAR(
    ce::GyroscopeModel::predictMeasurement(state),
    0.3,
    1e-12);
}

TEST(GyroscopeModel, HasExpectedJacobian)
{
  const auto H =
    ce::GyroscopeModel::jacobian();

  for (int i = 0;
       i < static_cast<int>(ce::kStateSize);
       ++i)
  {
    const double expected =
      (i == ce::kYawRate ||
       i == ce::kGyroBiasZ)
      ? 1.0
      : 0.0;

    EXPECT_DOUBLE_EQ(H(0, i), expected);
  }
}

TEST(GyroscopeModel, UpdateReducesInnovation)
{
  ce::PlanarHullEkf ekf;

  ce::StateVector mean =
    ce::StateVector::Zero();

  ce::StateCovariance covariance =
    ce::StateCovariance::Zero();

  covariance(ce::kYawRate, ce::kYawRate) = 1.0;
  covariance(ce::kGyroBiasZ, ce::kGyroBiasZ) = 0.01;

  ekf.reset(0.0, mean, covariance);

  ce::GyroscopeMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.angular_velocity_z = 0.5;
  measurement.variance = 0.04;

  const double innovation_before =
    measurement.angular_velocity_z -
    ce::GyroscopeModel::predictMeasurement(
      ekf.state().mean);

  ekf.processGyroscope(measurement);

  const double innovation_after =
    measurement.angular_velocity_z -
    ce::GyroscopeModel::predictMeasurement(
      ekf.state().mean);

  EXPECT_LT(
    std::abs(innovation_after),
    std::abs(innovation_before));

  // Larger prior on r: the correction goes mostly into r.
  EXPECT_GT(
    ekf.state().mean[ce::kYawRate],
    ekf.state().mean[ce::kGyroBiasZ]);
}

TEST(GyroscopeModel, UpdateReducesObservedUncertainty)
{
  ce::PlanarHullEkf ekf;

  ce::StateVector mean =
    ce::StateVector::Zero();

  ce::StateCovariance covariance =
    ce::StateCovariance::Identity();

  ekf.reset(0.0, mean, covariance);

  const double before =
    (
      ce::GyroscopeModel::jacobian() *
      ekf.state().covariance *
      ce::GyroscopeModel::jacobian().transpose()
    )(0, 0);

  ce::GyroscopeMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.angular_velocity_z = 0.3;
  measurement.variance = 0.01;

  ekf.processGyroscope(measurement);

  const double after =
    (
      ce::GyroscopeModel::jacobian() *
      ekf.state().covariance *
      ce::GyroscopeModel::jacobian().transpose()
    )(0, 0);

  EXPECT_LT(after, before);
}

TEST(GyroscopeModel, PredictsToMeasurementTimestamp)
{
  ce::PlanarHullEkf ekf;

  ce::StateVector mean =
    ce::StateVector::Zero();

  mean[ce::kForwardVelocity] = 0.2;

  ekf.reset(
    2.0,
    mean,
    0.01 * ce::StateCovariance::Identity());

  ce::GyroscopeMeasurement measurement;
  measurement.stamp = 3.0;
  measurement.angular_velocity_z = 0.0;
  measurement.variance = 0.01;

  ekf.processGyroscope(measurement);

  EXPECT_DOUBLE_EQ(ekf.state().stamp, 3.0);

  EXPECT_NEAR(
    ekf.state().mean[ce::kXHull],
    0.2,
    1e-12);
}

TEST(GyroscopeModel, RejectsNonPositiveVariance)
{
  ce::PlanarHullEkf ekf;

  ekf.reset(
    0.0,
    ce::StateVector::Zero(),
    ce::StateCovariance::Identity());

  ce::GyroscopeMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.angular_velocity_z = 0.0;
  measurement.variance = 0.0;

  EXPECT_THROW(
    ekf.processGyroscope(measurement),
    std::invalid_argument);
}