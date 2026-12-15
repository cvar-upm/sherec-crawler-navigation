// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/measurement_manager.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>

#include "crawler_estimator_core/math.hpp"

namespace crawler_estimator
{

namespace
{

double square(double x)
{
    return x * x;
}

std::size_t index(MeasurementKind kind)
{
    return static_cast<std::size_t>(kind);
}

void rejectUnknownKeys(const YAML::Node& node, const std::set<std::string>& known, const std::string& where)
{
    for (const auto& item : node) {
        const std::string key = item.first.as<std::string>();
        if (known.count(key) == 0) {
            throw std::runtime_error(where + ": unknown key '" + key + "'");
        }
    }
}

double positive(const YAML::Node& node, const char* key, double fallback, const std::string& where)
{
    if (!node[key]) return fallback;
    const double value = node[key].as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error(where + "." + key + " must be finite and > 0");
    }
    return value;
}

double nonNegative(const YAML::Node& node, const char* key, double fallback, const std::string& where)
{
    if (!node[key]) return fallback;
    const double value = node[key].as<double>();
    if (!std::isfinite(value) || value < 0.0) {
        throw std::runtime_error(where + "." + key + " must be finite and >= 0");
    }
    return value;
}

double sign(const YAML::Node& node, const char* key, const std::string& where)
{
    if (!node[key]) return 1.0;
    const double value = node[key].as<double>();
    if (value != 1.0 && value != -1.0) {
        throw std::runtime_error(where + "." + key + " must be +1 or -1");
    }
    return value;
}

} // namespace

// ---------------------------------------------------------------- configuration

Eigen::Matrix3d mountingFromRpyDeg(const YAML::Node& rpy)
{
    if (!rpy.IsSequence() || rpy.size() != 3) {
        throw std::runtime_error("mounting rpy_deg must be a list of 3 angles");
    }
    const double k = kPi / 180.0;
    return (Eigen::AngleAxisd(rpy[2].as<double>() * k, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy[1].as<double>() * k, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy[0].as<double>() * k, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

MeasurementManagerConfig parseMeasurementManagerConfig(const YAML::Node& node)
{
    const std::string where = "measurement_manager";
    MeasurementManagerConfig config;
    if (!node) return config;
    if (!node.IsMap()) throw std::runtime_error(where + " must be a map");

    rejectUnknownKeys(node,
                      {"inclinometer_source", "imu_rpy_deg", "inclinometer_rpy_deg", "left_motor_sign",
                       "right_motor_sign", "noise", "motor_hold_timeout", "motor_hold_period",
                       "motor_hold_current_change", "motor_hold_current_settle", "history_window", "imu_accelerometer", "motor_speed_source",
                       "motor_counts_per_rev", "motor_sample_period"},
                      where);

    if (node["inclinometer_source"]) {
        const std::string source = node["inclinometer_source"].as<std::string>();
        if (source != "angles" && source != "specific_force") {
            throw std::runtime_error(where + ".inclinometer_source must be angles or specific_force");
        }
        config.use_specific_force = (source == "specific_force");
    }
    if (node["imu_accelerometer"]) config.use_imu_accelerometer = node["imu_accelerometer"].as<bool>();

    if (node["imu_rpy_deg"]) config.R_body_imu = mountingFromRpyDeg(node["imu_rpy_deg"]);
    if (node["inclinometer_rpy_deg"]) config.R_body_inclinometer = mountingFromRpyDeg(node["inclinometer_rpy_deg"]);
    config.left_motor_sign = sign(node, "left_motor_sign", where);
    config.right_motor_sign = sign(node, "right_motor_sign", where);
    if (node["motor_speed_source"]) {
        const std::string source = node["motor_speed_source"].as<std::string>();
        if (source != "rpm" && source != "counts") throw std::runtime_error(where + ".motor_speed_source must be rpm or counts");
        config.motor_speed_source = source == "counts" ? MeasurementManagerConfig::MotorSpeedSource::kCounts
                                                       : MeasurementManagerConfig::MotorSpeedSource::kRpm;
    }
    config.motor_counts_per_rev = positive(node, "motor_counts_per_rev", config.motor_counts_per_rev, where);
    config.motor_sample_period = positive(node, "motor_sample_period", config.motor_sample_period, where);

    if (const auto noise = node["noise"]) {
        const std::string noise_where = where + ".noise";
        rejectUnknownKeys(noise,
                          {"gyro_std", "motor_rpm_std", "stale_rpm_std", "inclinometer_std", "specific_force_std",
                           "imu_accel_std"},
                          noise_where);
        config.gyro_std = positive(noise, "gyro_std", config.gyro_std, noise_where);
        config.motor_rpm_std = positive(noise, "motor_rpm_std", config.motor_rpm_std, noise_where);
        config.stale_rpm_std = nonNegative(noise, "stale_rpm_std", config.stale_rpm_std, noise_where);
        config.inclinometer_std = positive(noise, "inclinometer_std", config.inclinometer_std, noise_where);
        config.specific_force_std = positive(noise, "specific_force_std", config.specific_force_std, noise_where);
        config.imu_accel_std = positive(noise, "imu_accel_std", config.imu_accel_std, noise_where);
    }

    config.motor_hold_timeout = nonNegative(node, "motor_hold_timeout", config.motor_hold_timeout, where);
    config.motor_hold_period = positive(node, "motor_hold_period", config.motor_hold_period, where);
    config.motor_hold_current_change =
        nonNegative(node, "motor_hold_current_change", config.motor_hold_current_change, where);
    config.motor_hold_current_settle =
        nonNegative(node, "motor_hold_current_settle", config.motor_hold_current_settle, where);
    config.history_window = nonNegative(node, "history_window", config.history_window, where);
    return config;
}

// ---------------------------------------------------------------- manager

MeasurementManager::MeasurementManager(const MeasurementManagerConfig& config) : config_(config) {}

ManagedMeasurement MeasurementManager::make(MeasurementKind kind, double stamp, std::uint64_t sequence,
                                            double arrival_time)
{
    ++statistics_.received[index(kind)];

    ManagedMeasurement measurement;
    measurement.time.gateway_stamp = stamp;
    measurement.time.arrival_time = arrival_time;
    measurement.time.effective_stamp = stamp;
    measurement.sequence = sequence;

    auto& last = last_sequence_[index(kind)];
    if (last && *last == sequence) {
        measurement.duplicate = true;
        ++statistics_.duplicates[index(kind)];
    }
    last = sequence;
    return measurement;
}

void MeasurementManager::markRepeat(ManagedMeasurement& measurement, const Eigen::Vector3d& values)
{
    auto& last = last_values_[index(measurement.kind())];
    measurement.repeated_values = last && *last == values;
    last = values;
}

void MeasurementManager::rejectInvalid(MeasurementKind kind)
{
    ++statistics_.invalid[index(kind)];
}

void MeasurementManager::enqueue(ManagedMeasurement measurement)
{
    pending_.push_back({std::move(measurement), insertions_++});
}

void MeasurementManager::addGyroscope(const RawVector3Sample& sample, double arrival_time)
{
    if (!std::isfinite(sample.stamp) || !sample.vector.allFinite()) {
        rejectInvalid(MeasurementKind::kGyroscope);
        return;
    }
    ManagedMeasurement measurement = make(MeasurementKind::kGyroscope, sample.stamp, sample.sequence, arrival_time);

    GyroscopeMeasurement gyro;
    gyro.stamp = measurement.stamp();
    // Yaw rate = body z component of the angular velocity.
    gyro.angular_velocity_z = (config_.R_body_imu * sample.vector).z();
    gyro.variance = square(config_.gyro_std);
    measurement.payload = gyro;
    markRepeat(measurement, sample.vector);
    enqueue(std::move(measurement));
}

void MeasurementManager::addMotorStatus(const RawMotorStatus& status, double arrival_time)
{
    auto finite = [](const RawMotorChannel& channel) {
        return std::isfinite(channel.velocity_rpm) && std::isfinite(channel.current);
    };
    if (!std::isfinite(status.stamp) || !finite(status.left) || !finite(status.right)) {
        rejectInvalid(MeasurementKind::kMotorEncoder);
        return;
    }

    MotorTelemetry telemetry;
    telemetry.time.gateway_stamp = status.stamp;
    telemetry.time.arrival_time = arrival_time;
    telemetry.time.effective_stamp = status.stamp;
    telemetry.sequence = status.sequence;
    auto side = [](const RawMotorChannel& channel, double sign) {
        MotorSideTelemetry result;
        result.rpm = sign * channel.velocity_rpm;
        result.current = sign * channel.current;
        if (channel.position) result.position = static_cast<std::int64_t>(sign) * *channel.position;
        result.encoder_valid = channel.encoder_valid;
        result.encoder_fresh = channel.encoder_fresh;
        result.current_valid = channel.current_valid;
        result.current_fresh = channel.current_fresh;
        return result;
    };
    telemetry.left = side(status.left, config_.left_motor_sign);
    telemetry.right = side(status.right, config_.right_motor_sign);
    MotorSideTelemetry* tracks[2] = {&telemetry.left, &telemetry.right};
    for (std::size_t i = 0; i < 2; ++i) {
        MotorSideTelemetry& track = *tracks[i];
        if (!track.encoder_valid || !track.position) continue;
        const std::pair<std::int64_t, double> values{*track.position, track.rpm};
        if (!last_encoder_[i] && !track.encoder_fresh) continue;
        track.encoder_new = !last_encoder_[i] || *last_encoder_[i] != values;
        last_encoder_[i] = values;
    }
    if (config_.motor_speed_source == MeasurementManagerConfig::MotorSpeedSource::kCounts) countSpeeds(telemetry);
    motor_history_.push_back(telemetry);

    // Latest encoder speeds (every motor message repeats them).
    const bool encoders_valid = status.left.encoder_valid && status.right.encoder_valid;
    if (encoders_valid) {
        held_left_rpm_ = speed(telemetry, 0);
        held_right_rpm_ = speed(telemetry, 1);
        if (!hold_valid_) {
            last_encoder_stamp_ = status.stamp;
            hold_valid_ = true;
        }
    }

    const bool fresh_encoder = encoders_valid && (status.left.encoder_fresh || status.right.encoder_fresh);
    const MotorSideTelemetry* sides[2] = {&telemetry.left, &telemetry.right};
    for (int i = 0; i < 2; ++i) {
        auto& reference = hold_reference_current_[static_cast<std::size_t>(i)];
        if (!sides[i]->current_valid) continue;
        if (fresh_encoder || !reference) {
            reference = sides[i]->current;
        } else if (config_.motor_hold_current_change > 0.0 && !hold_paused_by_current_ &&
                   std::abs(sides[i]->current - *reference) > config_.motor_hold_current_change) {
            hold_paused_by_current_ = true;
            ++statistics_.hold_current_pauses;
        }
    }
    settleHoldCurrent(telemetry, fresh_encoder);

    // Only a fresh or new encoder value is a measurement.
    const bool new_encoder = encoders_valid && (telemetry.left.encoder_new || telemetry.right.encoder_new);
    if (!fresh_encoder && !new_encoder) {
        ++statistics_.motor_without_encoder;
        return;
    }
    hold_paused_by_current_ = false;

    ManagedMeasurement measurement = make(MeasurementKind::kMotorEncoder, status.stamp, status.sequence, arrival_time);

    MotorEncoderMeasurement motor;
    motor.stamp = measurement.stamp();
    motor.left_rpm = speed(telemetry, 0);
    motor.right_rpm = speed(telemetry, 1);
    // A side neither triggering nor new is its last value: stale.
    const double rpm_variance = square(config_.motor_rpm_std);
    const double stale_variance = square(config_.stale_rpm_std);
    const auto stale = [](const MotorSideTelemetry& side) { return !side.encoder_fresh && !side.encoder_new; };
    motor.left_rpm_variance = rpm_variance + (stale(telemetry.left) ? stale_variance : 0.0);
    motor.right_rpm_variance = rpm_variance + (stale(telemetry.right) ? stale_variance : 0.0);
    measurement.payload = motor;
    measurement.motor_telemetry = telemetry;

    last_encoder_stamp_ = motor.stamp;
    last_motor_update_stamp_ = motor.stamp;
    enqueue(std::move(measurement));
}

void MeasurementManager::settleHoldCurrent(const MotorTelemetry& telemetry, bool fresh_encoder)
{
    // A changed current pauses the hold (it may announce a motion before the encoder reports it). A current that
    // only moved to another steady value (the holding current ramping up after power-up or decaying after a stop)
    // ends the pause once it stayed there motor_hold_current_settle long.
    if (config_.motor_hold_current_settle <= 0.0 || fresh_encoder) {
        hold_settle_current_ = {};
        return;
    }
    const double stamp = telemetry.time.gateway_stamp;
    const MotorSideTelemetry* sides[2] = {&telemetry.left, &telemetry.right};
    bool settled = true;
    for (std::size_t i = 0; i < 2; ++i) {
        if (!sides[i]->current_valid) continue;
        auto& settle = hold_settle_current_[i];
        if (!settle || std::abs(sides[i]->current - settle->first) > config_.motor_hold_current_change) {
            settle = std::make_pair(sides[i]->current, stamp);
        }
        settled = settled && stamp - settle->second >= config_.motor_hold_current_settle;
    }
    if (!hold_paused_by_current_ || !settled) return;
    for (std::size_t i = 0; i < 2; ++i) {
        if (hold_settle_current_[i]) hold_reference_current_[i] = hold_settle_current_[i]->first;
    }
    hold_paused_by_current_ = false;
    ++statistics_.hold_current_settles;
}

void MeasurementManager::countSpeeds(const MotorTelemetry& telemetry)
{
    const MotorSideTelemetry* tracks[2] = {&telemetry.left, &telemetry.right};
    for (std::size_t i = 0; i < 2; ++i) {
        const MotorSideTelemetry& track = *tracks[i];
        if (!track.encoder_new || !track.position) continue;
        const double stamp = telemetry.time.gateway_stamp;
        auto& previous = count_samples_[i];
        double rpm = track.rpm;  // first sample: the driver's
        if (previous) {
            // Whole periods between the samples. A TPDO is silent while the counts do not change, so after a
            // longer gap, or one period missing while standing, they moved within the last period; one missing
            // while moving is a lost sample.
            double periods = std::max(1.0, std::round((stamp - previous->stamp) / config_.motor_sample_period));
            if (periods > 2.0 || (periods > 1.0 && std::abs(previous->rpm) < 1.0)) periods = 1.0;
            rpm = static_cast<double>(*track.position - previous->position) / config_.motor_counts_per_rev /
                  (periods * config_.motor_sample_period) * 60.0;
        }
        previous = CountSample{*track.position, stamp, rpm};
    }
}

double MeasurementManager::speed(const MotorTelemetry& telemetry, std::size_t side) const
{
    const MotorSideTelemetry& track = side == 0 ? telemetry.left : telemetry.right;
    if (config_.motor_speed_source == MeasurementManagerConfig::MotorSpeedSource::kRpm) return track.rpm;
    return count_samples_[side] ? count_samples_[side]->rpm : track.rpm;
}

void MeasurementManager::addInclination(const RawInclination& sample, double arrival_time)
{
    if (config_.use_specific_force) {
        ++statistics_.ignored_inclinometer_frames;
        return;
    }
    // Sines of the angles = gravity direction.
    const Eigen::Vector3d direction_sensor(std::sin(sample.angle_x), std::sin(sample.angle_y),
                                           std::sin(sample.angle_z));
    const double norm = direction_sensor.norm();
    if (!std::isfinite(sample.stamp) || !std::isfinite(norm) || norm < 0.5 || norm > 1.5) {
        rejectInvalid(MeasurementKind::kInclinometer);
        return;
    }
    ManagedMeasurement measurement = make(MeasurementKind::kInclinometer, sample.stamp, sample.sequence, arrival_time);

    // Direction in the body frame, as angles.
    const Eigen::Vector3d direction_body = (config_.R_body_inclinometer * direction_sensor).normalized();
    InclinometerMeasurement inclinometer;
    inclinometer.stamp = measurement.stamp();
    inclinometer.angle_x = std::asin(std::clamp(direction_body.x(), -1.0, 1.0));
    inclinometer.angle_y = std::asin(std::clamp(direction_body.y(), -1.0, 1.0));
    inclinometer.angle_z = std::asin(std::clamp(direction_body.z(), -1.0, 1.0));
    inclinometer.direction_variance = square(config_.inclinometer_std);
    measurement.payload = inclinometer;
    markRepeat(measurement, Eigen::Vector3d(sample.angle_x, sample.angle_y, sample.angle_z));
    enqueue(std::move(measurement));
}

void MeasurementManager::addInclinometerAcceleration(const RawVector3Sample& sample, double arrival_time)
{
    if (!config_.use_specific_force) {
        ++statistics_.ignored_inclinometer_frames;
        return;
    }
    if (!std::isfinite(sample.stamp) || !sample.vector.allFinite()) {
        rejectInvalid(MeasurementKind::kSpecificForce);
        return;
    }
    ManagedMeasurement measurement = make(MeasurementKind::kSpecificForce, sample.stamp, sample.sequence, arrival_time);

    SpecificForceMeasurement specific_force;
    specific_force.stamp = measurement.stamp();
    specific_force.specific_force = config_.R_body_inclinometer * sample.vector;
    specific_force.variance = square(config_.specific_force_std);
    measurement.payload = specific_force;
    markRepeat(measurement, sample.vector);
    enqueue(std::move(measurement));
}

void MeasurementManager::addImuAcceleration(const RawVector3Sample& sample, double arrival_time)
{
    if (!config_.use_imu_accelerometer) {
        ++statistics_.ignored_imu_accelerometer;
        return;
    }
    if (!std::isfinite(sample.stamp) || !sample.vector.allFinite()) {
        rejectInvalid(MeasurementKind::kImuSpecificForce);
        return;
    }
    ManagedMeasurement measurement =
        make(MeasurementKind::kImuSpecificForce, sample.stamp, sample.sequence, arrival_time);

    ImuSpecificForceMeasurement specific_force;
    specific_force.stamp = measurement.stamp();
    specific_force.specific_force = config_.R_body_imu * sample.vector;
    specific_force.variance = square(config_.imu_accel_std);
    measurement.payload = specific_force;
    markRepeat(measurement, sample.vector);
    enqueue(std::move(measurement));
}

void MeasurementManager::reportMissed(MeasurementKind kind, std::uint64_t count)
{
    statistics_.missed[index(kind)] += count;
    if (kind == MeasurementKind::kMotorEncoder && count > 0) {
        hold_valid_ = false;
    }
}

void MeasurementManager::startMotorHold(double stamp)
{
    hold_started_ = true;
    hold_valid_ = true;
    held_left_rpm_ = 0.0;
    held_right_rpm_ = 0.0;
    last_encoder_stamp_ = stamp;
    last_motor_update_stamp_ = stamp;
    hold_reference_current_ = {};
    hold_settle_current_ = {};
    hold_paused_by_current_ = false;
}

// Held encoder update: no TPDO for motor_hold_timeout means unchanged speeds.
void MeasurementManager::appendHeldMotor(std::vector<ManagedMeasurement>& batch)
{
    if (!hold_started_ || !hold_valid_ || hold_paused_by_current_ || config_.motor_hold_timeout <= 0.0 ||
        batch.empty()) {
        return;
    }
    for (const auto& measurement : batch) {
        if (measurement.kind() == MeasurementKind::kMotorEncoder) return;
    }

    const double latest = batch.back().stamp();
    if (latest - last_encoder_stamp_ <= config_.motor_hold_timeout ||
        latest - last_motor_update_stamp_ < config_.motor_hold_period) {
        return;
    }

    ManagedMeasurement measurement;
    measurement.time.gateway_stamp = latest;
    measurement.time.effective_stamp = latest;
    measurement.origin = MeasurementOrigin::kSyntheticHold;
    MotorEncoderMeasurement motor;
    motor.stamp = latest;
    motor.left_rpm = held_left_rpm_;
    motor.right_rpm = held_right_rpm_;
    motor.left_rpm_variance = square(config_.motor_rpm_std);
    motor.right_rpm_variance = square(config_.motor_rpm_std);
    measurement.payload = motor;
    batch.push_back(std::move(measurement));

    last_motor_update_stamp_ = latest;
    ++statistics_.synthetic_holds;
}

std::vector<ManagedMeasurement> MeasurementManager::takeReady()
{
    // Deterministic order.
    std::sort(pending_.begin(), pending_.end(), [](const Pending& lhs, const Pending& rhs) {
        const ManagedMeasurement& a = lhs.measurement;
        const ManagedMeasurement& b = rhs.measurement;
        return std::make_tuple(a.stamp(), a.sequence, a.payload.index(), lhs.insertion) <
               std::make_tuple(b.stamp(), b.sequence, b.payload.index(), rhs.insertion);
    });
    std::vector<ManagedMeasurement> batch;
    batch.reserve(pending_.size());
    for (auto& item : pending_) {
        batch.push_back(std::move(item.measurement));
    }
    pending_.clear();

    for (auto& measurement : batch) {
        if (measurement.stamp() + 1.0e-12 < last_released_stamp_) {
            measurement.out_of_order = true;
            ++statistics_.out_of_order[index(measurement.kind())];
        } else {
            last_released_stamp_ = measurement.stamp();
        }
    }

    appendHeldMotor(batch);

    for (const auto& measurement : batch) {
        ++statistics_.released[index(measurement.kind())];
        history_.push_back(measurement);
    }
    if (!batch.empty()) {
        prune(last_released_stamp_);
    }
    return batch;
}

void MeasurementManager::prune(double latest)
{
    const double oldest = latest - config_.history_window;
    while (!history_.empty() && history_.front().stamp() < oldest) {
        history_.pop_front();
    }
    while (!motor_history_.empty() && motor_history_.front().time.effective_stamp < oldest) {
        motor_history_.pop_front();
    }
}

void MeasurementManager::reset()
{
    pending_.clear();
    history_.clear();
    motor_history_.clear();
    last_sequence_ = {};
    last_values_ = {};
    last_encoder_ = {};
    last_released_stamp_ = -std::numeric_limits<double>::infinity();
    hold_started_ = false;
    hold_valid_ = false;
    insertions_ = 0;
    held_left_rpm_ = 0.0;
    held_right_rpm_ = 0.0;
    last_encoder_stamp_ = 0.0;
    last_motor_update_stamp_ = 0.0;
    hold_reference_current_ = {};
    hold_settle_current_ = {};
    hold_paused_by_current_ = false;
}

} // namespace crawler_estimator
