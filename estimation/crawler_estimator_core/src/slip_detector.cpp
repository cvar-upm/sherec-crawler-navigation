// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/slip_detector.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

#include "crawler_estimator_core/math.hpp"

namespace crawler_estimator
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double positive(const YAML::Node& node, const char* key, double fallback)
{
    if (!node[key]) return fallback;
    const double value = node[key].as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error(std::string("slip_detector.") + key + " must be positive");
    }
    return value;
}

// True once `condition` has held for `duration`.
bool heldFor(bool condition, double stamp, double duration, double& since)
{
    if (!condition) {
        since = kNaN;
        return false;
    }
    if (std::isnan(since)) since = stamp;
    return stamp - since >= duration - 1.0e-9;
}

} // namespace

SlipDetectorConfig parseSlipDetectorConfig(const YAML::Node& node)
{
    SlipDetectorConfig config;
    if (!node) return config;
    static const std::set<std::string> known{
        "steady_speed_change", "gyro_window", "yaw_rate_enter", "yaw_rate_exit", "yaw_enter_time",
        "yaw_exit_time", "accel_window", "accel_steady_range", "accel_enter_sigma", "accel_exit_sigma",
        "accel_enter_time", "accel_quiet_time", "accel_max_time", "accel_bias_std", "standing_speed",
        "unknown_slip_velocity_std"};
    if (node["enabled"]) {
        throw std::runtime_error("slip_detector.enabled was replaced by slip_estimator: detector");
    }
    for (const auto& entry : node) {
        const std::string key = entry.first.as<std::string>();
        if (!known.count(key)) throw std::runtime_error("slip_detector: unknown key " + key);
    }
    config.steady_speed_change = positive(node, "steady_speed_change", config.steady_speed_change);
    config.gyro_window = positive(node, "gyro_window", config.gyro_window);
    config.yaw_rate_enter = positive(node, "yaw_rate_enter", config.yaw_rate_enter);
    config.yaw_rate_exit = positive(node, "yaw_rate_exit", config.yaw_rate_exit);
    config.yaw_enter_time = positive(node, "yaw_enter_time", config.yaw_enter_time);
    config.yaw_exit_time = positive(node, "yaw_exit_time", config.yaw_exit_time);
    config.accel_window = positive(node, "accel_window", config.accel_window);
    config.accel_steady_range = positive(node, "accel_steady_range", config.accel_steady_range);
    config.accel_enter_sigma = positive(node, "accel_enter_sigma", config.accel_enter_sigma);
    config.accel_exit_sigma = positive(node, "accel_exit_sigma", config.accel_exit_sigma);
    config.accel_enter_time = positive(node, "accel_enter_time", config.accel_enter_time);
    config.accel_quiet_time = positive(node, "accel_quiet_time", config.accel_quiet_time);
    config.accel_max_time = positive(node, "accel_max_time", config.accel_max_time);
    config.accel_bias_std = positive(node, "accel_bias_std", config.accel_bias_std);
    config.standing_speed = positive(node, "standing_speed", config.standing_speed);
    config.unknown_slip_velocity_std = positive(node, "unknown_slip_velocity_std", config.unknown_slip_velocity_std);
    if (config.yaw_rate_exit > config.yaw_rate_enter || config.accel_exit_sigma > config.accel_enter_sigma) {
        throw std::runtime_error("slip_detector: the exit thresholds must not exceed the enter thresholds");
    }
    return config;
}

SlipDetector::SlipDetector(const SlipDetectorConfig& config, const MotorKinematics& kinematics,
                           const SpecificForceParameters& specific_force,
                           const SpecificForceParameters& imu_specific_force)
: config_(config),
  speed_per_rpm_(2.0 * kPi / 60.0 * kinematics.sprocket_radius / kinematics.gear_ratio),
  track_separation_(kinematics.track_separation),
  specific_force_model_(specific_force),
  specific_force_(specific_force),
  imu_specific_force_model_(imu_specific_force),
  imu_specific_force_(imu_specific_force)
{
}

void SlipDetector::observe(const ManagedMeasurement& measurement, const PlanarHullState& state)
{
    const double stamp = measurement.stamp();

    if (const auto* gyro = std::get_if<GyroscopeMeasurement>(&measurement.payload)) {
        gyro_.push_back({stamp, gyro->angular_velocity_z});
        while (gyro_.front().stamp < stamp - config_.gyro_window) gyro_.pop_front();
        return;
    }

    if (measurement.kind() == MeasurementKind::kMotorEncoder && measurement.motor_telemetry) {
        // Fresh values only.
        const MotorTelemetry& telemetry = *measurement.motor_telemetry;
        auto update = [this](Side& side, const MotorSideTelemetry& channel) {
            if (!channel.encoder_valid || !channel.encoder_fresh) return;
            side.has_previous = side.valid;
            side.previous_speed = side.speed;
            side.speed = speed_per_rpm_ * channel.rpm;
            side.valid = true;
        };
        update(left_, telemetry.left);
        update(right_, telemetry.right);
        encoder_speed_.push_back({stamp, encoderSpeed()});
        // Keep the value at the window start.
        while (encoder_speed_.size() > 1 && encoder_speed_[1].stamp <= stamp - config_.accel_window) {
            encoder_speed_.pop_front();
        }
        return;
    }

    if (const auto* force = std::get_if<SpecificForceMeasurement>(&measurement.payload)) {
        addAcceleration(stamp, *force, specific_force_model_, specific_force_.vibration_gain, state);
    } else if (const auto* imu = std::get_if<ImuSpecificForceMeasurement>(&measurement.payload)) {
        addAcceleration(stamp, *imu, imu_specific_force_model_, imu_specific_force_.vibration_gain, state);
    }
}

void SlipDetector::addAcceleration(double stamp, const SpecificForceMeasurement& measurement,
                                   const SpecificForceModel& model, double vibration_gain,
                                   const PlanarHullState& state)
{
    // Forward acceleration and its noise (sensor + vibration).
    const double acceleration = model.forwardAcceleration(state.mean, measurement);
    const double vibration = vibration_gain * 0.5 * (std::abs(left_.speed) + std::abs(right_.speed));
    const double variance = measurement.variance + vibration * vibration;
    if (status_.accel_slip && !acceleration_.empty()) {
        const double dt = stamp - acceleration_.back().stamp;
        slip_speed_change_ += acceleration * dt;
        slip_speed_variance_ += variance * dt * dt;
    }
    acceleration_.push_back({stamp, acceleration, variance});
    while (acceleration_.size() > 1 && acceleration_[1].stamp <= stamp - config_.accel_window) {
        acceleration_.pop_front();
    }
}

SlipEstimate SlipDetector::estimate(double stamp, const PlanarHullState& state)
{
    judgeYaw(stamp, state);
    judgeAcceleration(stamp);

    SlipEstimate estimate;
    estimate.stamp = stamp;
    estimate.left_probability = kClear;
    estimate.right_probability = kClear;
    if (status_.accel_slip) {
        // Ground speeds from the accelerometer speed and the gyro yaw rate.
        const double speed = slip_reference_speed_ + slip_speed_change_;
        double yaw_rate = state.mean[kYawRate];
        if (!gyro_.empty()) {
            double sum = 0.0;
            for (const Sample& sample : gyro_) sum += sample.value;
            yaw_rate = sum / static_cast<double>(gyro_.size()) - state.mean[kGyroBiasZ];
        }
        const double half_turn = 0.5 * yaw_rate * track_separation_;
        // Drift since the detection.
        const double drift = config_.accel_bias_std * (stamp - accel_slip_since_);
        const double variance = 2.0 * (slip_speed_variance_ + drift * drift + 1.0e-4);
        estimate.source = SlipSource::kAccelerometer;
        estimate.left_probability = estimate.right_probability = kDetected;
        estimate.left_velocity_mean = left_.speed - (speed - half_turn);
        estimate.right_velocity_mean = right_.speed - (speed + half_turn);
        estimate.left_velocity_variance = estimate.right_velocity_variance = variance;
    } else if (status_.yaw_slip) {
        const double unknown = config_.unknown_slip_velocity_std * config_.unknown_slip_velocity_std;
        estimate.source = SlipSource::kGyroYaw;
        if (status_.yaw_sides.left) {
            estimate.left_probability = kDetected;
            estimate.left_velocity_variance = unknown;
        }
        if (status_.yaw_sides.right) {
            estimate.right_probability = kDetected;
            estimate.right_velocity_variance = unknown;
        }
    }
    return estimate;
}

void SlipDetector::judgeYaw(double stamp, const PlanarHullState& state)
{
    status_.yaw_residual = kNaN;
    auto steady = [this](const Side& side) {
        return side.has_previous && std::abs(side.speed - side.previous_speed) < config_.steady_speed_change;
    };
    if (!steady(left_) || !steady(right_)) {
        return;  // no judgement: the state stays as it is
    }
    double sum = 0.0;
    int count = 0;
    for (const Sample& sample : gyro_) {
        if (sample.stamp > stamp - config_.gyro_window && sample.stamp <= stamp) {
            sum += sample.value;
            ++count;
        }
    }
    if (count == 0) return;

    const double residual =
        (right_.speed - left_.speed) / track_separation_ - (sum / count - state.mean[kGyroBiasZ]);
    status_.yaw_residual = residual;
    const double magnitude = std::abs(residual);
    if (!status_.yaw_slip) {
        status_.yaw_slip = heldFor(magnitude > config_.yaw_rate_enter, stamp, config_.yaw_enter_time, yaw_above_since_);
        if (status_.yaw_slip) {
            yaw_below_since_ = kNaN;
            // Sides fixed for the whole slip.
            status_.yaw_sides = attribute(residual, state);
        }
    } else if (heldFor(magnitude < config_.yaw_rate_exit, stamp, config_.yaw_exit_time, yaw_below_since_)) {
        status_.yaw_slip = false;
        yaw_above_since_ = kNaN;
    }
}

void SlipDetector::judgeAcceleration(double stamp)
{
    status_.accel_sigma = kNaN;
    const double window_start = stamp - config_.accel_window;
    // Needs samples over the whole window.
    if (acceleration_.size() < 3 || acceleration_.front().stamp > window_start + 0.1 * config_.accel_window) {
        return;
    }

    double variance = 0.0;
    const double accelerometer_change = accelerometerChange(window_start, stamp, variance);

    // Encoder speed at the window start and its range.
    const double now = encoderSpeed();
    double start = now;
    double low = now, high = now;
    for (const Sample& sample : encoder_speed_) {
        if (sample.stamp <= window_start) start = sample.value;
        low = std::min(low, sample.value);
        high = std::max(high, sample.value);
    }
    low = std::min(low, start);
    high = std::max(high, start);

    const double mismatch = (now - start) - accelerometer_change;
    const double sigma = std::abs(mismatch) / std::sqrt(variance + 1.0e-4);  // floor: 0.01 m/s
    const bool steady = high - low <= config_.accel_steady_range;
    if (steady) status_.accel_sigma = sigma;

    if (!status_.accel_slip) {
        status_.accel_slip = heldFor(steady && sigma > config_.accel_enter_sigma && !status_.yaw_slip, stamp,
                                     config_.accel_enter_time, accel_above_since_);
        if (status_.accel_slip) {
            accel_slip_speed_ = now;
            accel_slip_since_ = stamp;
            // Encoder speed at the window start + accelerometer speed change.
            slip_reference_speed_ = start;
            slip_speed_change_ = accelerometer_change;
            slip_speed_variance_ = variance;
        }
        return;
    }
    // Ends on a speed change, the time limit, or standing and quiet.
    const bool standing = std::abs(left_.speed) < config_.standing_speed && std::abs(right_.speed) < config_.standing_speed;
    double quiet_variance = 0.0;
    const double quiet_change = accelerometerChange(stamp - config_.accel_quiet_time, stamp, quiet_variance);
    const bool quiet = std::abs(quiet_change) < config_.accel_exit_sigma * std::sqrt(quiet_variance + 1.0e-4);
    // The yaw channel takes over.
    if (status_.yaw_slip || std::abs(now - accel_slip_speed_) > config_.accel_steady_range ||
        stamp - accel_slip_since_ > config_.accel_max_time || (standing && quiet)) {
        status_.accel_slip = false;
        accel_above_since_ = kNaN;
    }
}

double SlipDetector::accelerometerChange(double from, double to, double& variance) const
{
    double change = 0.0;
    variance = 0.0;
    for (std::size_t i = 1; i < acceleration_.size(); ++i) {
        const Sample& sample = acceleration_[i];
        if (sample.stamp > to) break;
        const double dt = sample.stamp - std::max(acceleration_[i - 1].stamp, from);
        if (dt <= 0.0) continue;
        change += sample.value * dt;
        variance += sample.variance * dt * dt;
    }
    return change;
}

SlipDetector::Sides SlipDetector::attribute(double residual, const PlanarHullState& state) const
{
    // Candidates: tracks spinning in their drive direction.
    const double left = left_.speed;
    const double right = right_.speed;
    const bool left_candidate = (residual < 0.0 && left > 0.0) || (residual > 0.0 && left < 0.0);
    const bool right_candidate = (residual > 0.0 && right > 0.0) || (residual < 0.0 && right < 0.0);
    if (left_candidate != right_candidate) return {left_candidate, right_candidate};
    if (!left_candidate) return {true, true};

    // Tie: the track moving uphill.
    const double uphill = std::sin(state.mean[kYawHull]) * std::sin(state.mean[kHullInclination]);
    if (std::abs(uphill) > 0.3) {
        return left * uphill > right * uphill ? Sides{true, false} : Sides{false, true};
    }
    return std::abs(left) > std::abs(right) ? Sides{true, false} : Sides{false, true};
}

} // namespace crawler_estimator
