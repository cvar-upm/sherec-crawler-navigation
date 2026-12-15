// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/motor_model.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi =
  3.14159265358979323846;

ce::MotorKinematics defaultKinematics()
{
  ce::MotorKinematics parameters;
  parameters.track_separation = 0.30;
  parameters.gear_ratio = 50.0;
  parameters.sprocket_radius = 0.04;
  return parameters;
}

double rpmToTrackVelocityScale()
{
  const ce::MotorKinematics p =
    defaultKinematics();

  return
    (2.0 * kPi / 60.0) *
    p.sprocket_radius /
    p.gear_ratio;
}

}  // namespace

TEST(MotorModel, EqualSpeedsProduceStraightMotion)
{
  ce::MotorModel model(defaultKinematics());

  ce::MotorEncoderMeasurement measurement;
  measurement.left_rpm = 100.0;
  measurement.right_rpm = 100.0;

  const Eigen::Vector2d z =
    model.measurementVector(measurement);

  EXPECT_NEAR(
    z[0],
    100.0 * rpmToTrackVelocityScale(),
    1e-12);

  EXPECT_NEAR(z[1], 0.0, 1e-12);
}

TEST(MotorModel, OppositeSpeedsProduceRotation)
{
  ce::MotorModel model(defaultKinematics());

  ce::MotorEncoderMeasurement measurement;
  measurement.left_rpm = -100.0;
  measurement.right_rpm = 100.0;

  const Eigen::Vector2d z =
    model.measurementVector(measurement);

  const double expected_yaw_rate =
    200.0 *
    rpmToTrackVelocityScale() /
    defaultKinematics().track_separation;

  EXPECT_NEAR(z[0], 0.0, 1e-12);
  EXPECT_NEAR(z[1], expected_yaw_rate, 1e-12);
}

TEST(MotorModel, PredictsForwardAndYawRateStates)
{
  ce::StateVector state =
    ce::StateVector::Zero();

  state[ce::kForwardVelocity] = 0.25;
  state[ce::kYawRate] = -0.3;

  const Eigen::Vector2d predicted =
    ce::MotorModel(defaultKinematics()).predictMeasurement(state);

  EXPECT_NEAR(predicted[0], 0.25, 1e-12);
  EXPECT_NEAR(predicted[1], -0.3, 1e-12);
}

TEST(MotorModel, VelocityWindowIsTheSpeedHalfAWindowEarlier)
{
  ce::MotorKinematics kinematics = defaultKinematics();
  kinematics.encoder_velocity_window = 0.01;
  const ce::MotorModel model(kinematics);

  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kForwardVelocity] = 0.25;
  state[ce::kForwardAcceleration] = 2.0;
  state[ce::kYawRate] = -0.3;

  // Mean speed over the last 10 ms while accelerating at 2 m/s^2.
  EXPECT_NEAR(model.predictMeasurement(state)[0], 0.24, 1e-12);
  EXPECT_NEAR(model.predictMeasurement(state)[1], -0.3, 1e-12);
  EXPECT_NEAR(model.predictTrack(state, ce::TrackSide::kLeft), 0.24 + 0.15 * 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(model.jacobian()(0, ce::kForwardAcceleration), -0.005);
  EXPECT_DOUBLE_EQ(model.trackJacobian(ce::TrackSide::kRight)(0, ce::kForwardAcceleration), -0.005);

  kinematics.encoder_velocity_window = -0.01;
  EXPECT_THROW(ce::MotorModel{kinematics}, std::invalid_argument);
}

TEST(MotorModel, CovarianceIsSymmetricPositive)
{
  ce::MotorModel model(defaultKinematics());

  ce::MotorEncoderMeasurement measurement;
  measurement.left_rpm_variance = 1.0;
  measurement.right_rpm_variance = 4.0;

  const Eigen::Matrix2d R =
    model.measurementCovariance(measurement, ce::StateVector::Zero());

  EXPECT_TRUE(R.isApprox(R.transpose(), 1e-12));
  EXPECT_GT(R.determinant(), 0.0);
  EXPECT_GT(R(0, 0), 0.0);
  EXPECT_GT(R(1, 1), 0.0);

  // Unequal variances correlate v and r.
  EXPECT_NE(R(0, 1), 0.0);
}

TEST(MotorModel, SlipYawRateRatioOnlyInflatesTheYawRateWhenTurning)
{
  ce::MotorKinematics kinematics = defaultKinematics();
  kinematics.slip_yaw_rate_ratio = 0.5;
  const ce::MotorModel nominal(defaultKinematics());
  const ce::MotorModel inflated(kinematics);

  ce::MotorEncoderMeasurement measurement;
  measurement.left_rpm = 1000.0;
  measurement.right_rpm = 3000.0;  // one side may be stale: the track speeds do not decide
  measurement.left_rpm_variance = 1.0;
  measurement.right_rpm_variance = 4.0;

  // Not turning (estimated yaw rate 0): no change at all.
  ce::StateVector state = ce::StateVector::Zero();
  EXPECT_TRUE(inflated.measurementCovariance(measurement, state).isApprox(
    nominal.measurementCovariance(measurement, state), 1e-15));

  // Turning: only the yaw-rate variance grows, by (ratio * r)^2.
  state[ce::kYawRate] = -0.4;
  const Eigen::Matrix2d R0 = nominal.measurementCovariance(measurement, state);
  const Eigen::Matrix2d R1 = inflated.measurementCovariance(measurement, state);
  EXPECT_DOUBLE_EQ(R1(0, 0), R0(0, 0));
  EXPECT_DOUBLE_EQ(R1(0, 1), R0(0, 1));
  EXPECT_NEAR(R1(1, 1), R0(1, 1) + 0.25 * 0.4 * 0.4, 1e-12);

  kinematics.slip_yaw_rate_ratio = -1.0;
  EXPECT_THROW(ce::MotorModel{kinematics}, std::invalid_argument);
}

TEST(MotorModel, EkfUpdateMovesVelocityAndYawRate)
{
  ce::PlanarHullEkf ekf(
    ce::ProcessNoise{},
    defaultKinematics());

  ce::StateVector mean =
    ce::StateVector::Zero();

  ce::StateCovariance covariance =
    ce::StateCovariance::Identity();

  ekf.reset(0.0, mean, covariance);

  ce::MotorEncoderMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.left_rpm = 100.0;
  measurement.right_rpm = 120.0;
  measurement.left_rpm_variance = 1.0;
  measurement.right_rpm_variance = 1.0;

  const ce::MotorModel model(defaultKinematics());
  const Eigen::Vector2d measured =
    model.measurementVector(measurement);

  ekf.processMotorEncoder(measurement);

  EXPECT_GT(
    ekf.state().mean[ce::kForwardVelocity],
    0.0);

  EXPECT_GT(
    ekf.state().mean[ce::kYawRate],
    0.0);

  EXPECT_NEAR(
    ekf.state().mean[ce::kForwardVelocity],
    measured[0],
    1e-3);

  EXPECT_NEAR(
    ekf.state().mean[ce::kYawRate],
    measured[1],
    1e-3);
}

TEST(MotorModel, MotorAndGyroCanCorrectBias)
{
  ce::PlanarHullEkf ekf(
    ce::ProcessNoise{},
    defaultKinematics());

  ce::StateVector mean =
    ce::StateVector::Zero();

  ce::StateCovariance covariance =
    ce::StateCovariance::Identity();

  ekf.reset(0.0, mean, covariance);

  // Motors indicate straight motion: yaw rate approximately zero.
  ce::MotorEncoderMeasurement motor;
  motor.stamp = 0.0;
  motor.left_rpm = 100.0;
  motor.right_rpm = 100.0;
  motor.left_rpm_variance = 0.01;
  motor.right_rpm_variance = 0.01;

  ekf.processMotorEncoder(motor);

  // Gyro 0.1 rad/s, motors r = 0: mostly gyro bias.
  ce::GyroscopeMeasurement gyro;
  gyro.stamp = 0.0;
  gyro.angular_velocity_z = 0.1;
  gyro.variance = 1.0e-4;

  ekf.processGyroscope(gyro);

  EXPECT_NEAR(
    ekf.state().mean[ce::kYawRate],
    0.0,
    1e-3);

  EXPECT_GT(
    ekf.state().mean[ce::kGyroBiasZ],
    0.05);
}

TEST(MotorModel, RejectsInvalidVariance)
{
  ce::PlanarHullEkf ekf(
    ce::ProcessNoise{},
    defaultKinematics());

  ekf.reset(
    0.0,
    ce::StateVector::Zero(),
    ce::StateCovariance::Identity());

  ce::MotorEncoderMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.left_rpm_variance = 0.0;
  measurement.right_rpm_variance = 1.0;

  EXPECT_THROW(
    ekf.processMotorEncoder(measurement),
    std::invalid_argument);
}
TEST(MotorModel, TwoTrackUpdatesEqualTheJointUpdate)
{
  // Without the skid-steer error the two sides are independent: left then right = both at once.
  const ce::MotorKinematics kinematics = defaultKinematics();
  ce::StateVector mean = ce::StateVector::Zero();
  mean[ce::kForwardVelocity] = 0.1;
  mean[ce::kYawRate] = 0.2;
  ce::StateCovariance covariance = 1e-2 * ce::StateCovariance::Identity();
  covariance(ce::kForwardVelocity, ce::kYawRate) = covariance(ce::kYawRate, ce::kForwardVelocity) = 3e-3;

  ce::MotorEncoderMeasurement measurement;
  measurement.stamp = 0.0;
  measurement.left_rpm = 1500.0;
  measurement.right_rpm = 2500.0;
  measurement.left_rpm_variance = 100.0;
  measurement.right_rpm_variance = 400.0;

  ce::PlanarHullEkf joint(ce::ProcessNoise{}, kinematics);
  joint.reset(0.0, mean, covariance);
  joint.processMotorEncoder(measurement);

  ce::PlanarHullEkf sides(ce::ProcessNoise{}, kinematics);
  sides.reset(0.0, mean, covariance);
  const ce::MotorModel& model = sides.motorModel();
  sides.processTrackEncoder(model.trackMeasurement(measurement, ce::TrackSide::kLeft, sides.state().mean));
  sides.processTrackEncoder(model.trackMeasurement(measurement, ce::TrackSide::kRight, sides.state().mean));

  EXPECT_TRUE(sides.state().mean.isApprox(joint.state().mean, 1e-12));
  EXPECT_TRUE(sides.state().covariance.isApprox(joint.state().covariance, 1e-12));
}

TEST(MotorModel, TrackVarianceIsTheMarginalOfTheJointCovariance)
{
  ce::MotorKinematics kinematics = defaultKinematics();
  kinematics.slip_yaw_rate_ratio = 1.0;
  const ce::MotorModel model(kinematics);
  ce::StateVector state = ce::StateVector::Zero();
  state[ce::kYawRate] = 0.3;

  ce::MotorEncoderMeasurement measurement;
  measurement.left_rpm = 1500.0;
  measurement.right_rpm = 2500.0;
  measurement.left_rpm_variance = 100.0;
  measurement.right_rpm_variance = 400.0;
  const Eigen::Matrix2d R = model.measurementCovariance(measurement, state);
  const Eigen::Vector2d v = model.measurementVector(measurement);
  const double half = 0.5 * kinematics.track_separation;

  for (const auto side : {ce::TrackSide::kLeft, ce::TrackSide::kRight}) {
    const double sign = side == ce::TrackSide::kLeft ? -1.0 : 1.0;
    const Eigen::RowVector2d a(1.0, sign * half);  // track speed from (v, r)
    const ce::TrackEncoderMeasurement track = model.trackMeasurement(measurement, side, state);
    EXPECT_NEAR(track.track_velocity, a * v, 1e-12);
    EXPECT_NEAR(track.variance, (a * R * a.transpose())(0, 0), 1e-15);
    EXPECT_NEAR(model.predictTrack(state, side), sign * half * 0.3, 1e-15);
  }
}
