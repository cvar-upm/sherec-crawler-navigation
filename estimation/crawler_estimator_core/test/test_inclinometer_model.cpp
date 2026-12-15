// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/inclinometer_model.hpp"
#include "crawler_estimator_core/math.hpp"

namespace ce = crawler_estimator;

TEST(InclinometerModel, FloorPointsAlongBodyZ)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kHullInclination] = 0.0;
  state[ce::kYawHull] = 1.2;

  const Eigen::Vector3d predicted =
    ce::InclinometerModel::predictMeasurement(state);

  EXPECT_NEAR(predicted.x(), 0.0, 1e-12);
  EXPECT_NEAR(predicted.y(), 0.0, 1e-12);
  EXPECT_NEAR(predicted.z(), 1.0, 1e-12);
}

TEST(InclinometerModel, MatchesVerticalWallFacingUp)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kHullInclination] =
    0.5 * ce::kPi;

  state[ce::kYawHull] =
    0.5 * ce::kPi;

  const Eigen::Vector3d predicted =
    ce::InclinometerModel::predictMeasurement(state);

  EXPECT_NEAR(predicted.x(), 1.0, 1e-12);
  EXPECT_NEAR(predicted.y(), 0.0, 1e-12);
  EXPECT_NEAR(predicted.z(), 0.0, 1e-12);
}

TEST(InclinometerModel, ConvertsPitchNinetyWithoutSingularity)
{
  ce::InclinometerMeasurement measurement;
  measurement.angle_x = 0.5 * ce::kPi;  // facing up: x axis vertical
  measurement.angle_z = 0.0;

  const Eigen::Vector3d measured =
    ce::InclinometerModel::measurementVector(
      measurement);

  EXPECT_NEAR(measured.x(), 1.0, 1e-12);
  EXPECT_NEAR(measured.y(), 0.0, 1e-12);
  EXPECT_NEAR(measured.z(), 0.0, 1e-12);
}

TEST(InclinometerModel, JacobianMatchesFiniteDifference)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kYawHull] = 0.7;
  state[ce::kHullInclination] = 1.1;

  constexpr double epsilon = 1.0e-7;

  const auto analytic =
    ce::InclinometerModel::jacobian(state);

  Eigen::Matrix<double, 3, ce::kStateSize>
    numerical;

  for (int column = 0;
       column < static_cast<int>(ce::kStateSize);
       ++column)
  {
    ce::StateVector plus = state;
    ce::StateVector minus = state;

    plus[column] += epsilon;
    minus[column] -= epsilon;

    numerical.col(column) =
      (
        ce::InclinometerModel::predictMeasurement(plus) -
        ce::InclinometerModel::predictMeasurement(minus)
      ) / (2.0 * epsilon);
  }

  EXPECT_TRUE(
    analytic.isApprox(numerical, 1.0e-7))
    << "Analytic:\n"
    << analytic
    << "\nNumerical:\n"
    << numerical;
}

TEST(InclinometerModel, FilteredDirectionIsTheDirectionTauEarlier)
{
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kYawHull] = 0.7;
  state[ce::kHullInclination] = 1.1;
  state[ce::kYawRate] = 0.5;

  ce::StateVector earlier = state;
  earlier[ce::kYawHull] = 0.7 - 0.5 * 0.01;
  EXPECT_TRUE(ce::InclinometerModel::predictMeasurement(state, 0.01).isApprox(
    ce::InclinometerModel::predictMeasurement(earlier), 1e-14));

  const double epsilon = 1.0e-7;
  const auto analytic = ce::InclinometerModel::jacobian(state, 0.01);
  for (int column = 0; column < static_cast<int>(ce::kStateSize); ++column) {
    ce::StateVector plus = state, minus = state;
    plus[column] += epsilon;
    minus[column] -= epsilon;
    const Eigen::Vector3d numerical = (ce::InclinometerModel::predictMeasurement(plus, 0.01) -
                                       ce::InclinometerModel::predictMeasurement(minus, 0.01)) / (2.0 * epsilon);
    EXPECT_NEAR((analytic.col(column) - numerical).norm(), 0.0, 1e-7) << "column " << column;
  }
}

TEST(InclinometerModel, UpdateCorrectsInclination)
{
  ce::PlanarHullEkf ekf;

  ce::StateVector mean =
    ce::StateVector::Zero();

  mean[ce::kYawHull] =
    0.5 * ce::kPi;

  // Initial estimate says 45 degrees.
  mean[ce::kHullInclination] =
    0.25 * ce::kPi;

  ce::StateCovariance covariance =
    0.1 * ce::StateCovariance::Identity();

  ekf.reset(0.0, mean, covariance);

  ce::InclinometerMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.angle_x = 0.5 * ce::kPi;  // facing up: x axis vertical
  measurement.angle_z = 0.0;
  measurement.direction_variance = 1.0e-4;

  const double error_before =
    std::abs(
      ekf.state().mean[ce::kHullInclination] -
      0.5 * ce::kPi);

  ekf.processInclinometer(measurement);

  const double error_after =
    std::abs(
      ekf.state().mean[ce::kHullInclination] -
      0.5 * ce::kPi);

  EXPECT_LT(error_after, error_before);
}

TEST(InclinometerModel, RejectsInvalidVariance)
{
  ce::PlanarHullEkf ekf;

  ekf.reset(
    0.0,
    ce::StateVector::Zero(),
    ce::StateCovariance::Identity());

  ce::InclinometerMeasurement measurement;
  measurement.direction_variance = 0.0;

  EXPECT_THROW(
    ekf.processInclinometer(measurement),
    std::invalid_argument);
}
TEST(PlanarHullEkf, MapsBackSideSolutionToFrontSide)
{
  // Facing up, filter on the back side of the plate (mirrored state).
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kXHull] = 0.3;
  mean[ce::kYHull] = -1.0;
  mean[ce::kYawHull] = -0.5 * ce::kPi;
  mean[ce::kHullInclination] = -0.5 * ce::kPi;

  ce::StateCovariance covariance = 0.01 * ce::StateCovariance::Identity();
  covariance(ce::kXHull, ce::kYawHull) = 0.002;
  covariance(ce::kYawHull, ce::kXHull) = 0.002;

  ce::PlanarHullEkf ekf;
  ekf.reset(0.0, mean, covariance);

  // Facing up on a wall: specific force along body +x.
  ce::InclinometerMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.angle_x = 0.5 * ce::kPi;  // facing up: x axis vertical
  measurement.angle_z = 0.0;
  measurement.direction_variance = 1.0e-6;
  ekf.processInclinometer(measurement);

  const ce::PlanarHullState& state = ekf.state();
  EXPECT_NEAR(state.hullInclination(), 0.5 * ce::kPi, 1e-6);
  EXPECT_NEAR(state.yawHull(), 0.5 * ce::kPi, 1e-6);
  EXPECT_NEAR(state.xHull(), -0.3, 1e-6);
  EXPECT_NEAR(state.yHull(), 1.0, 1e-6);
  // Cross terms between a flipped (x) and an unflipped (yaw) state change sign.
  EXPECT_LT(state.covariance(ce::kXHull, ce::kYawHull), 0.0);
}

TEST(InclinometerModel, YawFromMeasurementOnWall)
{
  // Wall, yaw 150 deg: direction (sin 150, cos 150, 0) -> angles (30, -60, 0) deg.
  ce::InclinometerMeasurement measurement;
  measurement.angle_x = 30.0 * ce::kPi / 180.0;
  measurement.angle_y = -60.0 * ce::kPi / 180.0;
  measurement.angle_z = 0.0;

  const auto yaw = ce::InclinometerModel::yawFromMeasurement(measurement);
  ASSERT_TRUE(yaw.has_value());
  EXPECT_NEAR(*yaw, 150.0 * ce::kPi / 180.0, 1e-9);

  // Facing up: x axis vertical.
  measurement.angle_x = 0.5 * ce::kPi;
  measurement.angle_y = 0.0;
  measurement.angle_z = 0.0;
  const auto up = ce::InclinometerModel::yawFromMeasurement(measurement);
  ASSERT_TRUE(up.has_value());
  EXPECT_NEAR(*up, 0.5 * ce::kPi, 1e-9);
}

TEST(InclinometerModel, YawFromMeasurementRoundTripsPrediction)
{
  for (const double inclination : {0.6, 0.5 * ce::kPi, 2.5}) {
    for (const double yaw : {-2.8, -1.0, 0.0, 0.4, 1.9, 3.0}) {
      ce::StateVector state = ce::StateVector::Zero();
      state[ce::kYawHull] = yaw;
      state[ce::kHullInclination] = inclination;
      const Eigen::Vector3d d = ce::InclinometerModel::predictMeasurement(state);

      ce::InclinometerMeasurement measurement;
      measurement.angle_x = std::asin(d.x());
      measurement.angle_y = std::asin(d.y());
      measurement.angle_z = std::asin(d.z());

      const auto estimated = ce::InclinometerModel::yawFromMeasurement(measurement);
      ASSERT_TRUE(estimated.has_value());
      EXPECT_NEAR(ce::wrapAngle(*estimated - yaw), 0.0, 1e-9);
    }
  }
}

TEST(InclinometerModel, YawFromMeasurementUnobservableOnFloor)
{
  ce::InclinometerMeasurement measurement;  // default: level
  EXPECT_FALSE(ce::InclinometerModel::yawFromMeasurement(measurement).has_value());
}

TEST(InclinometerModel, TangentBasisIsOrthonormalAndPerpendicular)
{
  const Eigen::Vector3d directions[] = {
    Eigen::Vector3d::UnitX(), -Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(),
    Eigen::Vector3d::UnitZ(), -Eigen::Vector3d::UnitZ(), Eigen::Vector3d(1.0, 1.0, 1.0).normalized(),
    Eigen::Vector3d(0.3, -0.9, 0.1).normalized()};

  for (const Eigen::Vector3d& d : directions) {
    const ce::InclinometerModel::TangentBasis E = ce::InclinometerModel::tangentBasis(d);
    EXPECT_NEAR((E * E.transpose() - Eigen::Matrix2d::Identity()).norm(), 0.0, 1e-12);
    EXPECT_NEAR((E * d).norm(), 0.0, 1e-12);
  }
}

TEST(PlanarHullEkf, WallFacingUpKeepsFiniteYawVariance)
{
  // Facing up: yaw corrected, posterior variance ~ measurement variance.
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kYawHull] = 95.0 * ce::kPi / 180.0;
  mean[ce::kHullInclination] = 0.5 * ce::kPi;

  ce::StateCovariance covariance = 1.0e-6 * ce::StateCovariance::Identity();
  covariance(ce::kYawHull, ce::kYawHull) = std::pow(10.0 * ce::kPi / 180.0, 2);

  ce::PlanarHullEkf ekf;
  ekf.reset(0.0, mean, covariance);

  const double sigma = 4.0e-4;
  ce::InclinometerMeasurement measurement;
  measurement.angle_x = 0.5 * ce::kPi;
  measurement.angle_z = 0.0;
  measurement.direction_variance = sigma * sigma;
  ekf.processInclinometer(measurement);

  const ce::PlanarHullState& state = ekf.state();
  EXPECT_NEAR(state.yawHull(), 0.5 * ce::kPi, 2.0e-3);
  const double yaw_variance = state.covariance(ce::kYawHull, ce::kYawHull);
  EXPECT_GT(yaw_variance, 0.5 * sigma * sigma);
  EXPECT_LT(yaw_variance, 1.0 * sigma * sigma);
}

TEST(PlanarHullEkf, LargeYawErrorMovesTowardsMeasurement)
{
  // Yaw 90 deg off: pulled back towards the truth.
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kHullInclination] = 0.5 * ce::kPi;

  ce::StateCovariance covariance = 1.0e-6 * ce::StateCovariance::Identity();
  covariance(ce::kYawHull, ce::kYawHull) = std::pow(30.0 * ce::kPi / 180.0, 2);
  covariance(ce::kYawRate, ce::kYawRate) = 0.04;

  ce::PlanarHullEkf ekf;
  ekf.reset(0.0, mean, covariance);

  ce::InclinometerMeasurement measurement;
  measurement.angle_x = 0.5 * ce::kPi;
  measurement.angle_z = 0.0;
  measurement.direction_variance = 1.6e-7;
  ekf.processInclinometer(measurement);

  EXPECT_GT(ekf.state().yawHull(), 0.5);
  EXPECT_LT(ekf.state().yawHull(), 0.5 * ce::kPi + 0.1);
  EXPECT_NEAR(ekf.state().yawRate(), 0.0, 1e-9);  // no cross-covariance: rate untouched
}

TEST(InclinometerModel, MeasurementVectorFromAngles)
{
  // SCL3300 angles: sin(angle_i) is the i-th component of the unit direction.
  ce::InclinometerMeasurement measurement;
  measurement.angle_x = std::asin(3.0 / 13.0);
  measurement.angle_y = std::asin(-4.0 / 13.0);
  measurement.angle_z = std::asin(12.0 / 13.0);

  const Eigen::Vector3d d = ce::InclinometerModel::measurementVector(measurement);
  EXPECT_NEAR(d.x(), 3.0 / 13.0, 1e-12);
  EXPECT_NEAR(d.y(), -4.0 / 13.0, 1e-12);
  EXPECT_NEAR(d.z(), 12.0 / 13.0, 1e-12);

  measurement.angle_x = measurement.angle_y = measurement.angle_z = 0.0;  // no direction
  EXPECT_THROW(ce::InclinometerModel::measurementVector(measurement), std::invalid_argument);
}
