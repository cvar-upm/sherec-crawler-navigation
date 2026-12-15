// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <variant>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/measurement_manager.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

ce::RawVector3Sample gyro(double stamp, std::uint64_t sequence, double z = 0.0)
{
  ce::RawVector3Sample sample;
  sample.stamp = stamp;
  sample.sequence = sequence;
  sample.vector = Eigen::Vector3d(0.0, 0.0, z);
  return sample;
}

ce::RawMotorStatus motor(double stamp, std::uint64_t sequence, double left_rpm, double right_rpm,
                         bool left_fresh, bool right_fresh)
{
  ce::RawMotorStatus status;
  status.stamp = stamp;
  status.sequence = sequence;
  status.left = {true, left_fresh, left_rpm, true, false, 1.5, std::nullopt};
  status.right = {true, right_fresh, right_rpm, true, false, 2.5, std::nullopt};
  return status;
}

ce::RawInclination inclination(double stamp, std::uint64_t sequence)
{
  ce::RawInclination sample;
  sample.stamp = stamp;
  sample.sequence = sequence;
  sample.angle_z = 0.5 * kPi;
  return sample;
}

}  // namespace

TEST(MeasurementManager, GyroYawRateIsTheBodyZComponent)
{
  ce::MeasurementManagerConfig config;
  config.R_body_imu = ce::mountingFromRpyDeg(YAML::Load("[180, 0, 0]"));  // z_imu = -z_body
  config.gyro_std = 0.01;
  ce::MeasurementManager manager(config);

  manager.addGyroscope(gyro(1.0, 7, 0.3), 42.0);
  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 1u);
  EXPECT_EQ(batch[0].kind(), ce::MeasurementKind::kGyroscope);
  EXPECT_EQ(batch[0].origin, ce::MeasurementOrigin::kSensor);
  EXPECT_EQ(batch[0].sequence, 7u);
  EXPECT_DOUBLE_EQ(batch[0].time.gateway_stamp, 1.0);
  EXPECT_DOUBLE_EQ(batch[0].time.effective_stamp, 1.0);
  EXPECT_DOUBLE_EQ(batch[0].time.arrival_time, 42.0);
  const auto& measurement = std::get<ce::GyroscopeMeasurement>(batch[0].payload);
  EXPECT_NEAR(measurement.angular_velocity_z, -0.3, 1e-12);
  EXPECT_DOUBLE_EQ(measurement.variance, 1e-4);
}

TEST(MeasurementManager, InclinometerDirectionIsRotatedIntoTheBody)
{
  // Simulator mounting: up = +y_incl; facing up a wall, up = +x_body.
  ce::MeasurementManagerConfig config;
  config.R_body_inclinometer = ce::mountingFromRpyDeg(YAML::Load("[180, 0, 90]"));
  ce::MeasurementManager manager(config);

  ce::RawInclination sample = inclination(1.0, 1);
  sample.angle_y = 0.5 * kPi;
  sample.angle_z = 0.0;
  manager.addInclination(sample);
  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 1u);
  const auto& measurement = std::get<ce::InclinometerMeasurement>(batch[0].payload);
  EXPECT_NEAR(measurement.angle_x, 0.5 * kPi, 1e-6);
  EXPECT_NEAR(measurement.angle_y, 0.0, 1e-6);
  EXPECT_NEAR(measurement.angle_z, 0.0, 1e-6);
}

TEST(MeasurementManager, MotorSignsStaleVarianceAndTelemetry)
{
  ce::MeasurementManagerConfig config;
  config.left_motor_sign = -1.0;  // mirrored motor
  config.motor_rpm_std = 10.0;
  config.stale_rpm_std = 500.0;
  ce::MeasurementManager manager(config);

  manager.addMotorStatus(motor(1.0, 3, -1000.0, 1200.0, true, false));
  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 1u);
  const auto& measurement = std::get<ce::MotorEncoderMeasurement>(batch[0].payload);
  EXPECT_DOUBLE_EQ(measurement.left_rpm, 1000.0);
  EXPECT_DOUBLE_EQ(measurement.right_rpm, 1200.0);
  EXPECT_DOUBLE_EQ(measurement.left_rpm_variance, 100.0);              // fresh
  EXPECT_DOUBLE_EQ(measurement.right_rpm_variance, 100.0 + 250000.0);  // repeated value

  ASSERT_TRUE(batch[0].motor_telemetry.has_value());
  EXPECT_DOUBLE_EQ(batch[0].motor_telemetry->left.current, -1.5);  // same sign as the rpm
  EXPECT_DOUBLE_EQ(batch[0].motor_telemetry->right.current, 2.5);
  EXPECT_TRUE(batch[0].motor_telemetry->left.encoder_fresh);
  EXPECT_FALSE(batch[0].motor_telemetry->right.encoder_fresh);
}

TEST(MeasurementManager, CountsSpeedIsTheMeanOverWholeSamplePeriods)
{
  ce::MeasurementManagerConfig config;
  config.left_motor_sign = -1.0;  // mirrored motor
  config.motor_speed_source = ce::MeasurementManagerConfig::MotorSpeedSource::kCounts;
  config.motor_counts_per_rev = 16384.0;
  config.motor_sample_period = 0.1;
  ce::MeasurementManager manager(config);
  auto add = [&](double stamp, std::uint64_t sequence, std::int64_t left, std::int64_t right, bool left_fresh,
                 bool right_fresh) {
    ce::RawMotorStatus status = motor(stamp, sequence, -590.0, 290.0, left_fresh, right_fresh);  // lagging rpm
    status.left.position = -left;
    status.right.position = right;
    manager.addMotorStatus(status);
    const auto batch = manager.takeReady();
    EXPECT_EQ(batch.size(), 1u);
    return std::get<ce::MotorEncoderMeasurement>(batch.back().payload);
  };
  const auto first = add(1.0, 1, 0, 0, true, true);
  EXPECT_DOUBLE_EQ(first.left_rpm, 590.0);  // no previous sample: the driver's
  const auto both = add(1.103, 2, 16384, 8192, true, true);
  EXPECT_DOUBLE_EQ(both.left_rpm, 600.0);   // one period, whatever the stamp jitter
  EXPECT_DOUBLE_EQ(both.right_rpm, 300.0);
  const auto right_only = add(1.2, 3, 16384, 16384, false, true);
  EXPECT_DOUBLE_EQ(right_only.left_rpm, 600.0);  // stale: its last speed
  EXPECT_DOUBLE_EQ(right_only.right_rpm, 300.0);
  EXPECT_GT(right_only.left_rpm_variance, right_only.right_rpm_variance);
  const auto after_silence = add(1.4, 4, 16384 + 1638, 16384, true, false);
  EXPECT_NEAR(after_silence.left_rpm, 60.0, 0.04);  // silent TPDOs: moved within the last period (1 count: 0.04)
  const auto lost = add(1.6, 5, 16384 + 1638 + 3277, 16384, true, false);
  EXPECT_NEAR(lost.left_rpm, 60.0, 0.04);  // one sample lost while moving: two periods
}

TEST(MeasurementManager, MotorMessageWithoutFreshEncoderIsTelemetryOnly)
{
  ce::MeasurementManager manager;
  ce::RawMotorStatus status = motor(1.0, 3, 100.0, 100.0, false, false);
  status.left.current_fresh = true;  // triggered by a current TPDO

  manager.addMotorStatus(status);

  EXPECT_TRUE(manager.takeReady().empty());
  ASSERT_EQ(manager.motorHistory().size(), 1u);
  EXPECT_TRUE(manager.motorHistory().front().left.current_fresh);
  EXPECT_EQ(manager.statistics().motor_without_encoder, 1u);
}

TEST(MeasurementManager, ReleasesInTimeOrder)
{
  ce::MeasurementManager manager;
  manager.addMotorStatus(motor(10.021, 5, 0.0, 0.0, true, true));
  manager.addGyroscope(gyro(10.018, 4));
  manager.addInclination(inclination(10.000, 3));

  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 3u);
  EXPECT_EQ(batch[0].kind(), ce::MeasurementKind::kInclinometer);
  EXPECT_EQ(batch[1].kind(), ce::MeasurementKind::kGyroscope);
  EXPECT_EQ(batch[2].kind(), ce::MeasurementKind::kMotorEncoder);
}

TEST(MeasurementManager, EqualStampsKeepTheGatewayOrder)
{
  // Quantised gateway stamps can be equal; the shared gateway sequence still orders them.
  ce::MeasurementManager manager;
  manager.addMotorStatus(motor(1.0, 10, 0.0, 0.0, true, true));
  manager.addGyroscope(gyro(1.0, 9));
  manager.addInclination(inclination(1.0, 8));

  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 3u);
  EXPECT_EQ(batch[0].sequence, 8u);
  EXPECT_EQ(batch[1].sequence, 9u);
  EXPECT_EQ(batch[2].sequence, 10u);
}

TEST(MeasurementManager, RejectsInvalidSamples)
{
  ce::MeasurementManager manager;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  manager.addGyroscope(gyro(nan, 1));
  manager.addGyroscope(gyro(1.0, 2, inf));
  manager.addMotorStatus(motor(1.0, 3, nan, 0.0, true, true));
  ce::RawMotorStatus bad_current = motor(1.0, 4, 0.0, 0.0, true, true);
  bad_current.right.current = inf;
  manager.addMotorStatus(bad_current);
  ce::RawInclination no_direction = inclination(1.0, 5);
  no_direction.angle_z = 0.0;  // all angles 0: zero vector, no direction
  manager.addInclination(no_direction);
  ce::RawInclination nan_angle = inclination(1.0, 6);
  nan_angle.angle_x = nan;
  manager.addInclination(nan_angle);

  EXPECT_TRUE(manager.takeReady().empty());
  EXPECT_TRUE(manager.motorHistory().empty());
  const auto& invalid = manager.statistics().invalid;
  EXPECT_EQ(invalid[0], 2u);  // gyro
  EXPECT_EQ(invalid[1], 2u);  // motor
  EXPECT_EQ(invalid[2], 2u);  // inclinometer
  EXPECT_EQ(manager.statistics().received[0], 0u);

  ce::MeasurementManagerConfig config;
  config.use_specific_force = true;
  ce::MeasurementManager force_manager(config);
  ce::RawVector3Sample accel = gyro(1.0, 7);
  accel.vector.x() = nan;
  force_manager.addInclinometerAcceleration(accel);
  EXPECT_TRUE(force_manager.takeReady().empty());
  EXPECT_EQ(force_manager.statistics().invalid[3], 1u);
}

TEST(MeasurementManager, FlagsDuplicatesAndOutOfOrderSamples)
{
  ce::MeasurementManager manager;
  manager.addGyroscope(gyro(2.0, 10));
  manager.takeReady();

  manager.addGyroscope(gyro(2.0, 10));  // delivered again
  manager.addGyroscope(gyro(1.5, 11));  // older than what was released
  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 2u);
  EXPECT_TRUE(batch[0].out_of_order);  // 1.5 s
  EXPECT_FALSE(batch[0].duplicate);
  EXPECT_TRUE(batch[1].duplicate);     // 2.0 s, sequence 10 again
  EXPECT_FALSE(batch[1].out_of_order);

  const auto& statistics = manager.statistics();
  EXPECT_EQ(statistics.duplicates[0], 1u);
  EXPECT_EQ(statistics.out_of_order[0], 1u);
  EXPECT_EQ(statistics.received[0], 3u);
}

TEST(MeasurementManager, HoldsTheEncoderSpeedsWhileNoTpdoArrives)
{
  ce::MeasurementManagerConfig config;
  config.motor_hold_timeout = 0.15;
  config.motor_hold_period = 0.02;
  ce::MeasurementManager manager(config);

  auto held_after = [&](double stamp, std::uint64_t sequence) {
    manager.addGyroscope(gyro(stamp, sequence));
    const auto batch = manager.takeReady();
    return batch.size() == 2 && batch.back().origin == ce::MeasurementOrigin::kSyntheticHold;
  };

  EXPECT_FALSE(held_after(0.20, 1));  // not started yet
  manager.startMotorHold(0.20);
  EXPECT_FALSE(held_after(0.30, 2));  // within the timeout
  EXPECT_TRUE(held_after(0.36, 3));   // standstill: zero speeds applied
  EXPECT_FALSE(held_after(0.37, 4));  // within the hold period
  EXPECT_TRUE(held_after(0.39, 5));

  manager.addMotorStatus(motor(0.40, 6, 300.0, 400.0, true, true));
  manager.takeReady();
  EXPECT_FALSE(held_after(0.50, 7));
  manager.addGyroscope(gyro(0.56, 8));
  const auto batch = manager.takeReady();
  ASSERT_EQ(batch.size(), 2u);
  const auto& held = std::get<ce::MotorEncoderMeasurement>(batch[1].payload);
  EXPECT_DOUBLE_EQ(held.left_rpm, 300.0);  // the last speeds, not zero
  EXPECT_DOUBLE_EQ(held.right_rpm, 400.0);
  EXPECT_DOUBLE_EQ(held.stamp, 0.56);
  EXPECT_FALSE(batch[1].motor_telemetry.has_value());
  EXPECT_EQ(manager.statistics().synthetic_holds, 3u);
}

TEST(MeasurementManager, LostMotorMessagePausesTheHeldUpdate)
{
  ce::MeasurementManagerConfig config;
  config.motor_hold_timeout = 0.15;
  config.motor_hold_period = 0.02;
  ce::MeasurementManager manager(config);
  manager.startMotorHold(0.0);

  auto held = [&](double stamp, std::uint64_t sequence) -> std::optional<ce::MotorEncoderMeasurement> {
    manager.addGyroscope(gyro(stamp, sequence));
    const auto batch = manager.takeReady();
    if (batch.size() == 2 && batch.back().origin == ce::MeasurementOrigin::kSyntheticHold) {
      return std::get<ce::MotorEncoderMeasurement>(batch.back().payload);
    }
    return std::nullopt;
  };

  manager.addMotorStatus(motor(0.10, 1, 300.0, 400.0, true, true));
  manager.takeReady();
  ASSERT_TRUE(held(0.30, 2));

  // The lost message may have changed the speeds: no held update until a motor message arrives.
  manager.reportMissed(ce::MeasurementKind::kMotorEncoder, 1);
  EXPECT_FALSE(held(0.35, 3));
  EXPECT_FALSE(held(0.50, 4));

  // A current TPDO triggers the next message; it repeats the gateway's latest encoder speeds.
  ce::RawMotorStatus status = motor(0.51, 5, 500.0, 600.0, false, false);
  status.left.current_fresh = true;
  manager.addMotorStatus(status);
  EXPECT_TRUE(manager.takeReady().empty());  // no new encoder value: telemetry only
  EXPECT_FALSE(held(0.60, 6));               // the timeout restarts at 0.51

  const auto resumed = held(0.70, 7);
  ASSERT_TRUE(resumed);
  EXPECT_DOUBLE_EQ(resumed->left_rpm, 500.0);  // the speeds after the lost message
  EXPECT_DOUBLE_EQ(resumed->right_rpm, 600.0);
}

TEST(MeasurementManager, CurrentChangePausesTheHeldUpdate)
{
  ce::MeasurementManagerConfig config;
  config.motor_hold_timeout = 0.15;
  config.motor_hold_period = 0.02;
  config.motor_hold_current_change = 0.3;
  ce::MeasurementManager manager(config);
  manager.startMotorHold(0.0);

  auto held = [&](double stamp, std::uint64_t sequence) {
    manager.addGyroscope(gyro(stamp, sequence));
    const auto batch = manager.takeReady();
    return batch.size() == 2 && batch.back().origin == ce::MeasurementOrigin::kSyntheticHold;
  };
  auto current = [&](double stamp, std::uint64_t sequence, double left_current) {
    ce::RawMotorStatus status = motor(stamp, sequence, 0.0, 0.0, false, false);
    status.left.current = left_current;
    status.left.current_fresh = true;
    manager.addMotorStatus(status);
    manager.takeReady();
  };

  current(0.10, 1, -1.2);  // standstill current: the reference
  current(0.20, 2, -1.3);  // small change: still standing
  EXPECT_TRUE(held(0.25, 3));

  // The motors start: the current jumps before the first encoder TPDO.
  current(0.30, 4, -2.1);
  EXPECT_FALSE(held(0.35, 5));
  EXPECT_FALSE(held(0.50, 6));
  EXPECT_EQ(manager.statistics().hold_current_pauses, 1u);

  // The encoder TPDO reports the new speeds; its current is the new reference.
  ce::RawMotorStatus status = motor(0.52, 7, 300.0, 300.0, true, true);
  status.left.current = -2.1;
  manager.addMotorStatus(status);
  manager.takeReady();
  current(0.60, 8, -2.0);
  EXPECT_FALSE(held(0.65, 9));  // within the timeout
  EXPECT_TRUE(held(0.70, 10));
}

TEST(MeasurementManager, SettledCurrentEndsTheHoldPause)
{
  ce::MeasurementManagerConfig config;
  config.motor_hold_timeout = 0.15;
  config.motor_hold_period = 0.02;
  config.motor_hold_current_change = 0.3;
  config.motor_hold_current_settle = 0.3;
  ce::MeasurementManager manager(config);
  manager.startMotorHold(0.0);

  auto held = [&](double stamp, std::uint64_t sequence) {
    manager.addGyroscope(gyro(stamp, sequence));
    const auto batch = manager.takeReady();
    return batch.size() == 2 && batch.back().origin == ce::MeasurementOrigin::kSyntheticHold;
  };
  auto current = [&](double stamp, std::uint64_t sequence, double left_current) {
    ce::RawMotorStatus status = motor(stamp, sequence, 0.0, 0.0, false, false);
    status.left.current = left_current;
    status.left.current_fresh = true;
    manager.addMotorStatus(status);
    manager.takeReady();
  };

  current(0.10, 1, 0.0);
  // The holding current ramps up after power-up while the motors stand: a pause.
  current(0.20, 2, -1.2);
  EXPECT_FALSE(held(0.25, 3));
  current(0.30, 4, -1.25);
  current(0.40, 5, -1.2);
  EXPECT_FALSE(held(0.45, 6));  // steady for 0.2 s only
  current(0.50, 7, -1.15);      // steady since 0.20
  EXPECT_EQ(manager.statistics().hold_current_settles, 1u);
  EXPECT_TRUE(held(0.55, 8));

  // The settled value is the reference: a change from it pauses again.
  current(0.60, 9, -1.6);
  EXPECT_FALSE(held(0.65, 10));
  EXPECT_EQ(manager.statistics().hold_current_pauses, 2u);
}

TEST(MeasurementManager, ImuAccelerometerIsRotatedIntoTheBodyFrameWhenOn)
{
  ce::RawVector3Sample sample = gyro(1.0, 1);
  sample.vector = Eigen::Vector3d(-9.8, 0.1, 0.2);

  ce::MeasurementManager off;  // default: not used
  off.addImuAcceleration(sample);
  EXPECT_TRUE(off.takeReady().empty());
  EXPECT_EQ(off.statistics().ignored_imu_accelerometer, 1u);

  ce::MeasurementManagerConfig config = ce::parseMeasurementManagerConfig(
    YAML::Load("{imu_accelerometer: true, imu_rpy_deg: [0, 0, 180], noise: {imu_accel_std: 0.1}}"));
  ce::MeasurementManager manager(config);
  manager.addImuAcceleration(sample);
  const auto batch = manager.takeReady();
  ASSERT_EQ(batch.size(), 1u);
  EXPECT_EQ(batch[0].kind(), ce::MeasurementKind::kImuSpecificForce);
  const auto& imu = std::get<ce::ImuSpecificForceMeasurement>(batch[0].payload);
  EXPECT_TRUE(imu.specific_force.isApprox(Eigen::Vector3d(9.8, -0.1, 0.2), 1e-12));  // x, y flipped
  EXPECT_DOUBLE_EQ(imu.variance, 0.01);
}

TEST(MeasurementManager, IgnoresTheInclinometerFrameNotSelected)
{
  ce::MeasurementManagerConfig config;
  config.use_specific_force = true;
  ce::MeasurementManager manager(config);

  manager.addInclination(inclination(1.0, 1));
  ce::RawVector3Sample accel = gyro(1.0, 2);
  accel.vector = Eigen::Vector3d(0.0, 0.0, 9.8);
  manager.addInclinometerAcceleration(accel);
  const auto batch = manager.takeReady();

  ASSERT_EQ(batch.size(), 1u);
  EXPECT_EQ(batch[0].kind(), ce::MeasurementKind::kSpecificForce);
  EXPECT_EQ(manager.statistics().ignored_inclinometer_frames, 1u);
}

TEST(MeasurementManager, KeepsOnlyTheHistoryWindow)
{
  ce::MeasurementManagerConfig config;
  config.history_window = 0.5;
  ce::MeasurementManager manager(config);

  for (int i = 0; i <= 10; ++i) {
    manager.addGyroscope(gyro(0.1 * i, i));
    manager.takeReady();
  }

  ASSERT_FALSE(manager.history().empty());
  EXPECT_GE(manager.history().front().stamp(), 1.0 - 0.5 - 1e-9);
  EXPECT_DOUBLE_EQ(manager.history().back().stamp(), 1.0);
}

TEST(MeasurementManager, ParsesTheYamlSection)
{
  const YAML::Node node = YAML::Load(R"(
inclinometer_source: specific_force
imu_rpy_deg: [0, 0, 180]
left_motor_sign: -1
noise: {gyro_std: 0.003, motor_rpm_std: 10, stale_rpm_std: 0}
motor_hold_timeout: 0.2
motor_hold_current_change: 0.4
history_window: 1.0
motor_speed_source: counts
motor_sample_period: 0.05
)");
  const ce::MeasurementManagerConfig config = ce::parseMeasurementManagerConfig(node);

  EXPECT_TRUE(config.use_specific_force);
  EXPECT_NEAR(config.R_body_imu(0, 0), -1.0, 1e-12);
  EXPECT_DOUBLE_EQ(config.left_motor_sign, -1.0);
  EXPECT_DOUBLE_EQ(config.right_motor_sign, 1.0);
  EXPECT_DOUBLE_EQ(config.gyro_std, 0.003);
  EXPECT_DOUBLE_EQ(config.stale_rpm_std, 0.0);
  EXPECT_DOUBLE_EQ(config.inclinometer_std, ce::MeasurementManagerConfig{}.inclinometer_std);
  EXPECT_DOUBLE_EQ(config.motor_hold_timeout, 0.2);
  EXPECT_DOUBLE_EQ(config.motor_hold_current_change, 0.4);
  EXPECT_DOUBLE_EQ(config.history_window, 1.0);
  EXPECT_EQ(config.motor_speed_source, ce::MeasurementManagerConfig::MotorSpeedSource::kCounts);
  EXPECT_DOUBLE_EQ(config.motor_sample_period, 0.05);
  EXPECT_DOUBLE_EQ(config.motor_counts_per_rev, 16384.0);
}

TEST(MeasurementManager, RejectsInvalidYaml)
{
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("motor_hold_timout: 0.2")), std::runtime_error);
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("noise: {gyro: 0.1}")), std::runtime_error);
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("left_motor_sign: 2")), std::runtime_error);
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("noise: {gyro_std: 0}")), std::runtime_error);
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("inclinometer_source: both")), std::runtime_error);
  EXPECT_THROW(ce::parseMeasurementManagerConfig(YAML::Load("motor_speed_source: encoder")), std::runtime_error);
}
