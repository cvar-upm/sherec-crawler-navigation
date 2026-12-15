// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/slip_filter.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi = 3.14159265358979323846;

const ce::MotorKinematics kKinematics{};  // B = 0.3 m
const double kSpeedPerRpm = 2.0 * kPi / 60.0 * kKinematics.sprocket_radius / kKinematics.gear_ratio;
const ce::SpecificForceParameters kSpecificForce{};

// Truth of both tracks [m/s]: ground speeds and slip velocities (track speed = ground + slip).
struct Truth
{
    double ground_l{0.0}, ground_r{0.0};
    double slip_l{0.0}, slip_r{0.0};
};

// Facing up a vertical wall.
ce::PlanarHullState facingUp()
{
    ce::PlanarHullState state;
    state.mean = ce::StateVector::Zero();
    state.mean[ce::kYawHull] = 0.5 * kPi;
    state.mean[ce::kHullInclination] = 0.5 * kPi;
    return state;
}

// Feeds a slip filter consistent sensor data from a truth profile: gyro and accelerometer at
// 100 Hz, encoder messages at 50 Hz (both sides fresh, or alternating with the other side stale).
class Rig
{
public:
    explicit Rig(const ce::SlipFilterConfig& config = {}) : filter_(config, kKinematics, kSpecificForce, kSpecificForce) {}

    void run(double until, const std::function<Truth(double)>& truth, bool alternate_fresh = false)
    {
        const ce::PlanarHullState state = facingUp();
        while (t_ < until - 1e-9) {
            t_ += kStep;
            const Truth now = truth(t_);
            const double speed = 0.5 * (now.ground_l + now.ground_r);
            const double yaw_rate = (now.ground_r - now.ground_l) / kKinematics.track_separation;
            const double acceleration = started_ ? (speed - speed_) / kStep : 0.0;
            speed_ = speed;
            started_ = true;

            filter_.observe(gyro(t_, yaw_rate), state);
            filter_.observe(specificForce(t_ + 0.001, acceleration), state);
            if (++step_ % 2 == 0) {
                const bool fresh_l = !alternate_fresh || (step_ / 2) % 2 == 0;
                const bool fresh_r = !alternate_fresh || (step_ / 2) % 2 == 1;
                if (fresh_l) track_l_ = now.ground_l + now.slip_l;
                if (fresh_r) track_r_ = now.ground_r + now.slip_r;
                filter_.observe(encoders(t_ + 0.002, fresh_l, fresh_r), state);
                estimates_.push_back(filter_.estimate(t_ + 0.002, state));
            }
        }
    }

    const ce::SlipEstimate& last() const { return estimates_.back(); }
    const std::vector<ce::SlipEstimate>& estimates() const { return estimates_; }
    const ce::SlipFilter& filter() const { return filter_; }

private:
    static constexpr double kStep = 0.01;

    static ce::ManagedMeasurement gyro(double stamp, double yaw_rate)
    {
        ce::ManagedMeasurement measurement;
        measurement.time.effective_stamp = stamp;
        measurement.payload = ce::GyroscopeMeasurement{stamp, yaw_rate, 4e-6};
        return measurement;
    }

    static ce::ManagedMeasurement specificForce(double stamp, double forward_acceleration)
    {
        ce::ManagedMeasurement measurement;
        measurement.time.effective_stamp = stamp;
        measurement.payload = ce::SpecificForceMeasurement{
            stamp, Eigen::Vector3d(kSpecificForce.gravity + forward_acceleration, 0.0, 0.0), 1.6e-5};
        return measurement;
    }

    // As the manager makes it: 10 rpm noise, 500 rpm more on the stale side.
    ce::ManagedMeasurement encoders(double stamp, bool fresh_l, bool fresh_r) const
    {
        ce::ManagedMeasurement measurement;
        measurement.time.effective_stamp = stamp;
        ce::MotorEncoderMeasurement motor;
        motor.stamp = stamp;
        motor.left_rpm = track_l_ / kSpeedPerRpm;
        motor.right_rpm = track_r_ / kSpeedPerRpm;
        motor.left_rpm_variance = 100.0 + (fresh_l ? 0.0 : 250000.0);
        motor.right_rpm_variance = 100.0 + (fresh_r ? 0.0 : 250000.0);
        measurement.payload = motor;
        ce::MotorTelemetry telemetry;
        telemetry.left = {motor.left_rpm, 0.0, true, fresh_l, true, false, std::nullopt};
        telemetry.right = {motor.right_rpm, 0.0, true, fresh_r, true, false, std::nullopt};
        measurement.motor_telemetry = telemetry;
        return measurement;
    }

    ce::SlipFilter filter_;
    double t_{0.0};
    int step_{0};
    bool started_{false};
    double speed_{0.0};
    double track_l_{0.0}, track_r_{0.0};
    std::vector<ce::SlipEstimate> estimates_;
};

// Linear ramp from `from` to `to` over [start, start + duration].
double ramp(double t, double start, double duration, double from, double to)
{
    const double x = std::clamp((t - start) / duration, 0.0, 1.0);
    return from + x * (to - from);
}

}  // namespace

TEST(SlipFilter, ParsesTheYamlSection)
{
    const auto config = ce::parseSlipFilterConfig(YAML::Load("{grip_std: 0.02, uphill_factor: 5}"));
    EXPECT_DOUBLE_EQ(config.grip_std, 0.02);
    EXPECT_DOUBLE_EQ(config.uphill_factor, 5.0);
    EXPECT_THROW(ce::parseSlipFilterConfig(YAML::Load("{grip_sdt: 0.02}")), std::runtime_error);
    EXPECT_THROW(ce::parseSlipFilterConfig(YAML::Load("{grip_std: -1}")), std::runtime_error);
    EXPECT_EQ(ce::parseSlipFilterConfig(YAML::Load("{time_source: oracle}")).time_source,
              ce::SlipFilterConfig::TimeSource::kOracle);
    EXPECT_THROW(ce::parseSlipFilterConfig(YAML::Load("{time_source: pdf}")), std::runtime_error);
    const auto noise = ce::parseSlipFilterConfig(YAML::Load("{encoder_std: 0.01, common_slip_std: 0.5}"));
    EXPECT_DOUBLE_EQ(noise.encoder_std, 0.01);
    EXPECT_DOUBLE_EQ(noise.common_slip_std, 0.5);
    EXPECT_DOUBLE_EQ(ce::parseSlipFilterConfig(YAML::Load("{standing_slide_std: 0.3}")).standing_slide_std, 0.3);
}

TEST(SlipFilter, NoSlipStaysNearZero)
{
    // Accelerates to 0.3 m/s and drives straight: no slip.
    Rig rig;
    rig.run(3.0, [](double t) {
        const double v = ramp(t, 0.5, 0.5, 0.0, 0.3);
        return Truth{v, v, 0.0, 0.0};
    });
    for (const auto& e : rig.estimates()) {
        EXPECT_NEAR(e.left_velocity_mean, 0.0, 0.02) << "t " << e.stamp;
        EXPECT_NEAR(e.right_velocity_mean, 0.0, 0.02) << "t " << e.stamp;
        EXPECT_FALSE(e.anySlipping()) << "t " << e.stamp;
    }
}

TEST(SlipFilter, TurnWithOneSpinningTrack)
{
    // Turning right in place facing up: the left track (moving up) spins completely, the right
    // grips. The gyro sees s_R - s_L, the accelerometer the robot's backward start.
    Rig rig;
    rig.run(3.0, [](double t) {
        const double track = ramp(t, 1.0, 0.1, 0.0, 0.3);
        return Truth{0.0, -track, track, 0.0};
    });
    const ce::SlipEstimate& e = rig.last();
    EXPECT_NEAR(e.right_velocity_mean - e.left_velocity_mean, -0.3, 0.02);  // differential
    EXPECT_NEAR(e.left_velocity_mean, 0.3, 0.05);
    EXPECT_NEAR(e.right_velocity_mean, 0.0, 0.05);
    EXPECT_TRUE(e.leftSlipping());
    EXPECT_FALSE(e.rightSlipping());
    const auto& modes = rig.filter().status().mode_probability;
    EXPECT_GT(modes[1], 0.5);  // left slips
}

// Driving at 0.3 m/s, then stuck within `stop_time` while both tracks keep turning.
Truth stuck(double t, double stop_time)
{
    const double track = ramp(t, 0.5, 0.5, 0.0, 0.3);
    const double ground = t < 2.0 ? track : ramp(t, 2.0, stop_time, 0.3, 0.0);
    return Truth{ground, ground, track - ground, track - ground};
}

TEST(SlipFilter, StuckWithBothTracksSpinning)
{
    // Common slip: only the accelerometer sees the stop; the estimate holds while spinning on.
    Rig rig;
    rig.run(4.0, [](double t) { return stuck(t, 0.05); });
    const ce::SlipEstimate& e = rig.last();
    EXPECT_NEAR(e.left_velocity_mean, 0.3, 0.08);
    EXPECT_NEAR(e.right_velocity_mean, 0.3, 0.08);
    EXPECT_TRUE(e.leftSlipping());
    EXPECT_TRUE(e.rightSlipping());
    EXPECT_GT(rig.filter().status().mode_probability[3], 0.5);  // both slip
}

TEST(SlipFilter, CommonSlipStdWidensBothSlipping)
{
    // The same, with the common slip uncertainty: same means, wider and correlated output.
    Rig plain;
    plain.run(4.0, [](double t) { return stuck(t, 0.05); });
    ce::SlipFilterConfig config;
    config.common_slip_std = 0.5;
    Rig widened(config);
    widened.run(4.0, [](double t) { return stuck(t, 0.05); });
    const ce::SlipEstimate& a = plain.last();
    const ce::SlipEstimate& b = widened.last();
    const double p = widened.filter().status().mode_probability[3];
    EXPECT_DOUBLE_EQ(b.left_velocity_mean, a.left_velocity_mean);
    EXPECT_NEAR(b.left_velocity_variance, a.left_velocity_variance + p * 0.25, 1e-12);
    EXPECT_NEAR(b.right_velocity_variance, a.right_velocity_variance + p * 0.25, 1e-12);
}

TEST(SlipFilter, EncoderStdReplacesTheManagersNoise)
{
    // The one-track spin and the stuck robot, with a configured encoder noise instead of the manager's.
    ce::SlipFilterConfig config;
    config.encoder_std = 0.003;
    Rig spin(config);
    spin.run(3.0, [](double t) {
        const double track = ramp(t, 1.0, 0.1, 0.0, 0.3);
        return Truth{0.0, -track, track, 0.0};
    });
    EXPECT_NEAR(spin.last().left_velocity_mean, 0.3, 0.05);
    EXPECT_NEAR(spin.last().right_velocity_mean, 0.0, 0.05);
    EXPECT_TRUE(spin.last().leftSlipping());
    EXPECT_FALSE(spin.last().rightSlipping());
    Rig stuck_rig(config);
    stuck_rig.run(4.0, [](double t) { return stuck(t, 0.05); });
    EXPECT_NEAR(stuck_rig.last().left_velocity_mean, 0.3, 0.08);
    EXPECT_GT(stuck_rig.filter().status().mode_probability[3], 0.5);
}

TEST(SlipFilter, GentleCommonSlipIsNotSeen)
{
    // Known limitation: a stop over 0.2 s (2 sigma per step against the vibration) is not detected.
    Rig rig;
    rig.run(4.0, [](double t) { return stuck(t, 0.2); });
    EXPECT_FALSE(rig.last().anySlipping());
}

TEST(SlipFilter, SlideWithStandingTracks)
{
    // Parked, the robot slides down (-2 m/s^2 for 0.5 s), then stops within 0.2 s.
    Rig rig;
    auto profile = [](double t) {
        const double ground = t < 2.5 ? ramp(t, 2.0, 0.5, 0.0, -1.0) : ramp(t, 2.5, 0.2, -1.0, 0.0);
        return Truth{ground, ground, -ground, -ground};
    };
    rig.run(2.5, profile);
    EXPECT_NEAR(rig.last().left_velocity_mean, 1.0, 0.2);
    EXPECT_TRUE(rig.last().leftSlipping() && rig.last().rightSlipping());
    rig.run(4.0, profile);
    EXPECT_NEAR(rig.last().left_velocity_mean, 0.0, 0.05);
    EXPECT_FALSE(rig.last().anySlipping());
}

TEST(SlipFilter, StandingSlideStdWidensUnconfirmedGrip)
{
    // Up the wall, the tracks stop at 2 s and the robot slides back (from -0.2 m/s, decelerating at 0.26 m/s^2):
    // wider output while the tracks stand and the accelerometer is not quiet.
    auto profile = [](double t) {
        const double track = t < 2.0 ? ramp(t, 1.0, 0.3, 0.0, 0.3) : ramp(t, 2.0, 0.1, 0.3, 0.0);
        const double ground = t < 2.0 ? track : t < 2.1 ? ramp(t, 2.0, 0.1, 0.3, -0.2) : std::min(0.0, -0.2 + 0.26 * (t - 2.1));
        return Truth{ground, ground, track - ground, track - ground};
    };
    ce::SlipFilterConfig config;
    config.standing_slide_std = 0.3;
    Rig plain, widened(config);
    plain.run(2.6, profile);
    widened.run(2.6, profile);
    EXPECT_DOUBLE_EQ(widened.last().left_velocity_mean, plain.last().left_velocity_mean);
    EXPECT_NEAR(widened.last().left_velocity_variance, plain.last().left_velocity_variance + 0.09, 1e-12);
    EXPECT_NEAR(widened.last().right_velocity_variance, plain.last().right_velocity_variance + 0.09, 1e-12);
    // Standing still and quiet again.
    plain.run(4.0, profile);
    widened.run(4.0, profile);
    EXPECT_DOUBLE_EQ(widened.last().left_velocity_variance, plain.last().left_velocity_variance);
}

TEST(SlipFilter, GripAgainAfterStandingStill)
{
    // Stuck and spinning, then the tracks stop and the robot stands still.
    Rig rig;
    auto profile = [](double t) {
        Truth truth = stuck(t, 0.05);
        if (t >= 4.0) {
            const double track = ramp(t, 4.0, 0.1, 0.3, 0.0);
            truth = Truth{0.0, 0.0, track, track};
        }
        return truth;
    };
    rig.run(4.0, profile);
    ASSERT_TRUE(rig.last().anySlipping());
    rig.run(6.0, profile);
    const ce::SlipEstimate& e = rig.last();
    EXPECT_NEAR(e.left_velocity_mean, 0.0, 0.05);
    EXPECT_NEAR(e.right_velocity_mean, 0.0, 0.05);
    EXPECT_FALSE(e.anySlipping());
}

TEST(SlipFilter, VarianceAndProbabilitiesStayValid)
{
    Rig rig;
    rig.run(6.0, [](double t) {
        const double track = ramp(t, 0.5, 0.3, 0.0, 0.3);
        const double ground = t < 3.0 ? track : ramp(t, 3.0, 0.2, 0.3, -0.5);  // slides back
        return Truth{ground, ground, track - ground, track - ground};
    });
    for (const auto& e : rig.estimates()) {
        EXPECT_TRUE(std::isfinite(e.left_velocity_mean) && std::isfinite(e.right_velocity_mean));
        EXPECT_GT(e.left_velocity_variance, 0.0);
        EXPECT_GT(e.right_velocity_variance, 0.0);
        EXPECT_GE(e.left_probability, 0.0);
        EXPECT_LE(e.left_probability, 1.0);
        EXPECT_GE(e.right_probability, 0.0);
        EXPECT_LE(e.right_probability, 1.0);
    }
    double sum = 0.0;
    for (const double p : rig.filter().status().mode_probability) {
        EXPECT_GE(p, 0.0);
        sum += p;
    }
    EXPECT_NEAR(sum, 1.0, 1e-9);
}

TEST(SlipFilter, StaleSideDoesNotLookLikeSlip)
{
    // CAN timing: each encoder message carries only one fresh side, the other is up to one
    // message older. While accelerating the two sides differ, which is not a turn.
    Rig rig;
    rig.run(3.0, [](double t) {
        const double v = ramp(t, 0.5, 0.3, 0.0, 0.3);
        return Truth{v, v, 0.0, 0.0};
    }, true);
    for (const auto& e : rig.estimates()) {
        EXPECT_NEAR(e.right_velocity_mean - e.left_velocity_mean, 0.0, 0.05) << "t " << e.stamp;
        EXPECT_FALSE(e.anySlipping()) << "t " << e.stamp;
    }
}

namespace
{

// Messages with the true sampling times, each delivered after its delay and processed in arrival order:
// gyro and accelerometer at 50 Hz, one encoder message per track at 10 Hz each (15 ms apart).
struct Delays
{
    double gyro{0.0}, accel{0.0}, encoder{0.0};
};

struct DelayedRun
{
    std::vector<ce::SlipEstimate> estimates;
    ce::SlipFilter::Status status;
};

DelayedRun delayedRun(const ce::SlipFilterConfig& config, const Delays& delays, double until,
                      const std::function<Truth(double)>& truth)
{
    std::vector<std::pair<double, ce::ManagedMeasurement>> messages;
    // Also the delay model's view: a delta PDF at the true delay and the same sample ids.
    const auto delta = [](double delay) {
        return std::make_shared<const ce::DiscreteDelayDistribution>(ce::DiscreteDelayDistribution::delta(delay));
    };
    const auto add = [&messages, &delta](double sample, double delay, ce::MeasurementPayload payload) {
        ce::ManagedMeasurement measurement;
        measurement.time.gateway_stamp = measurement.time.effective_stamp = sample + delay;
        measurement.time.sample = ce::OracleSample{sample, messages.size()};
        measurement.time.sample_id = messages.size();
        measurement.time.delay = delta(delay);
        measurement.payload = std::move(payload);
        messages.emplace_back(sample + delay, std::move(measurement));
    };
    const auto speed = [&truth](double t) {
        const Truth now = truth(t);
        return 0.5 * (now.ground_l + now.ground_r);
    };
    for (double t = 0.02; t < until; t += 0.02) {
        const Truth now = truth(t);
        add(t, delays.gyro, ce::GyroscopeMeasurement{t, (now.ground_r - now.ground_l) / kKinematics.track_separation, 4e-6});
        const double acceleration = (speed(t + 0.001) - speed(t - 0.001)) / 0.002;
        add(t, delays.accel, ce::SpecificForceMeasurement{
            t, Eigen::Vector3d(kSpecificForce.gravity + acceleration, 0.0, 0.0), 1.6e-5});
    }
    std::array<double, 2> track{};
    std::array<std::uint64_t, 2> id{};
    for (double t = 0.1; t < until; t += 0.1) {
        for (std::size_t side = 0; side < 2; ++side) {
            const double sample = t + 0.015 * static_cast<double>(side);
            const Truth now = truth(sample);
            track[side] = side == 0 ? now.ground_l + now.slip_l : now.ground_r + now.slip_r;
            ce::ManagedMeasurement measurement;
            measurement.time.gateway_stamp = measurement.time.effective_stamp = sample + delays.encoder;
            measurement.time.track_samples[side] = ce::OracleSample{sample, ++id[side]};
            measurement.time.track_sample_ids[side] = id[side];
            measurement.time.track_delays[side] = delta(delays.encoder);
            ce::MotorEncoderMeasurement motor;
            motor.stamp = sample + delays.encoder;
            motor.left_rpm = track[0] / kSpeedPerRpm;
            motor.right_rpm = track[1] / kSpeedPerRpm;
            motor.left_rpm_variance = 100.0 + (side == 0 ? 0.0 : 250000.0);
            motor.right_rpm_variance = 100.0 + (side == 1 ? 0.0 : 250000.0);
            measurement.payload = motor;
            ce::MotorTelemetry telemetry;
            telemetry.left.encoder_fresh = side == 0;
            telemetry.right.encoder_fresh = side == 1;
            measurement.motor_telemetry = telemetry;
            messages.emplace_back(sample + delays.encoder, std::move(measurement));
        }
    }
    std::stable_sort(messages.begin(), messages.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });

    ce::SlipFilter filter(config, kKinematics, kSpecificForce, kSpecificForce);
    const ce::PlanarHullState state = facingUp();
    DelayedRun run;
    for (const auto& [arrival, measurement] : messages) {
        filter.observe(measurement, state);
        if (measurement.kind() == ce::MeasurementKind::kMotorEncoder) {
            run.estimates.push_back(filter.estimate(arrival, state));
        }
    }
    run.status = filter.status();
    return run;
}

ce::SlipFilterConfig oracleConfig()
{
    ce::SlipFilterConfig config;
    config.time_source = ce::SlipFilterConfig::TimeSource::kOracle;
    return config;
}

// Drives off and stops, turns left in place and back, without slip.
Truth turns(double t)
{
    const double v = ramp(t, 0.5, 0.2, 0.0, 0.3) - ramp(t, 1.5, 0.2, 0.0, 0.3);
    const double turn = ramp(t, 2.0, 0.1, 0.0, 0.1) - ramp(t, 2.6, 0.1, 0.0, 0.1);
    return Truth{v - turn, v + turn, 0.0, 0.0};
}

}  // namespace

TEST(SlipFilter, OracleTimesAsWithoutTheDelays)
{
    // Stressed CAN delays (encoders 40 ms, gyro 18 ms, accelerometer 9 ms): with the true sampling times the
    // estimates are about those without delays; with the gateway stamps they differ more.
    const Delays delays{0.018, 0.009, 0.040};
    const auto undelayed = delayedRun({}, {}, 3.0, turns);
    const auto known = delayedRun(oracleConfig(), delays, 3.0, turns);
    const auto gateway = delayedRun({}, delays, 3.0, turns);
    ASSERT_EQ(known.estimates.size(), undelayed.estimates.size());
    double known_difference = 0.0, gateway_difference = 0.0;
    for (std::size_t i = 0; i < known.estimates.size(); ++i) {
        EXPECT_NEAR(known.estimates[i].stamp, undelayed.estimates[i].stamp + delays.encoder, 1e-9) << i;
        for (const bool right : {false, true}) {
            const auto slip = [right](const ce::SlipEstimate& e) {
                return right ? e.right_velocity_mean : e.left_velocity_mean;
            };
            known_difference = std::max(known_difference, std::abs(slip(known.estimates[i]) - slip(undelayed.estimates[i])));
            gateway_difference = std::max(gateway_difference, std::abs(slip(gateway.estimates[i]) - slip(undelayed.estimates[i])));
        }
    }
    // The accelerometer integral ends at the track sample, not at the accelerometer sample before it.
    EXPECT_LT(known_difference, 2e-3);
    EXPECT_GT(gateway_difference, 3.0 * known_difference);
    EXPECT_EQ(known.status.late_samples, 0u);
    EXPECT_EQ(known.status.missing_oracle, 0u);
}

TEST(SlipFilter, ModelTimesAreTheOracleForExactPdfs)
{
    // The delay model's times (gateway stamp - PDF mean, online ids): with exact delta PDFs as the oracle.
    const Delays delays{0.018, 0.009, 0.040};
    ce::SlipFilterConfig config;
    config.time_source = ce::SlipFilterConfig::TimeSource::kModel;
    const auto model = delayedRun(config, delays, 3.0, turns);
    const auto known = delayedRun(oracleConfig(), delays, 3.0, turns);
    ASSERT_EQ(model.estimates.size(), known.estimates.size());
    for (std::size_t i = 0; i < model.estimates.size(); ++i) {
        EXPECT_NEAR(model.estimates[i].left_velocity_mean, known.estimates[i].left_velocity_mean, 1e-12) << i;
        EXPECT_NEAR(model.estimates[i].right_velocity_variance, known.estimates[i].right_velocity_variance, 1e-12) << i;
    }
    EXPECT_EQ(model.status.missing_oracle, 0u);
    EXPECT_EQ(ce::parseSlipFilterConfig(YAML::Load("{time_source: model}")).time_source,
              ce::SlipFilterConfig::TimeSource::kModel);
}

TEST(SlipFilter, LateAccelerometerSamplesLeaveNoGap)
{
    // The accelerometer later than the encoders: its samples just before a track sample come after that
    // estimate. They are not used, but the speed change still covers the whole time: no slip while driving off.
    const auto late = delayedRun(oracleConfig(), {0.0, 0.03, 0.001}, 3.0, turns);
    EXPECT_GT(late.status.late_samples, 0u);
    for (const auto& e : late.estimates) {
        EXPECT_NEAR(e.left_velocity_mean, 0.0, 0.02) << "t " << e.stamp;
        EXPECT_NEAR(e.right_velocity_mean, 0.0, 0.02) << "t " << e.stamp;
        EXPECT_FALSE(e.anySlipping()) << "t " << e.stamp;
    }
}

TEST(SlipFilter, OracleCountsMissingTimes)
{
    // Without the oracle's sampling time: the gateway stamp, counted.
    ce::SlipFilter filter(oracleConfig(), kKinematics, kSpecificForce, kSpecificForce);
    ce::ManagedMeasurement gyro;
    gyro.time.effective_stamp = 0.1;
    gyro.payload = ce::GyroscopeMeasurement{0.1, 0.0, 4e-6};
    filter.observe(gyro, facingUp());
    EXPECT_EQ(filter.status().missing_oracle, 1u);
}
