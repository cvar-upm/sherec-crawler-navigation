// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/slip_filter.hpp"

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

constexpr double kMinimumProbability = 1.0e-6;  // per mode

double positive(const YAML::Node& node, const char* key, double fallback)
{
    if (!node[key]) return fallback;
    const double value = node[key].as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error(std::string("slip_filter.") + key + " must be positive");
    }
    return value;
}

double logNormal(double innovation, double variance)
{
    return -0.5 * (std::log(2.0 * kPi * variance) + innovation * innovation / variance);
}

} // namespace

SlipFilterConfig parseSlipFilterConfig(const YAML::Node& node)
{
    SlipFilterConfig config;
    if (!node) return config;
    static const std::set<std::string> known{"grip_std", "grip_time_constant", "slip_rate_std",
                                             "slip_time_constant", "slip_onset_rate", "slip_end_rate",
                                             "uphill_factor", "uphill_speed", "common_slip_onset_rate", "common_slip_std",
                                             "gyro_window", "stale_time",
                                             "accel_relative_error", "encoder_std", "standing_speed", "quiet_time",
                                             "standstill_slip_std", "standing_slide_std", "slide_speed",
                                             "time_source", "history_span"};
    for (const auto& entry : node) {
        const std::string key = entry.first.as<std::string>();
        if (!known.count(key)) throw std::runtime_error("slip_filter: unknown key " + key);
    }
    config.grip_std = positive(node, "grip_std", config.grip_std);
    config.grip_time_constant = positive(node, "grip_time_constant", config.grip_time_constant);
    config.slip_rate_std = positive(node, "slip_rate_std", config.slip_rate_std);
    config.slip_time_constant = positive(node, "slip_time_constant", config.slip_time_constant);
    config.slip_onset_rate = positive(node, "slip_onset_rate", config.slip_onset_rate);
    config.slip_end_rate = positive(node, "slip_end_rate", config.slip_end_rate);
    config.uphill_factor = positive(node, "uphill_factor", config.uphill_factor);
    config.common_slip_onset_rate = positive(node, "common_slip_onset_rate", config.common_slip_onset_rate);
    config.common_slip_std = positive(node, "common_slip_std", config.common_slip_std);
    config.uphill_speed = positive(node, "uphill_speed", config.uphill_speed);
    config.gyro_window = positive(node, "gyro_window", config.gyro_window);
    config.stale_time = positive(node, "stale_time", config.stale_time);
    config.accel_relative_error = positive(node, "accel_relative_error", config.accel_relative_error);
    config.encoder_std = positive(node, "encoder_std", config.encoder_std);
    config.standing_speed = positive(node, "standing_speed", config.standing_speed);
    config.quiet_time = positive(node, "quiet_time", config.quiet_time);
    config.standstill_slip_std = positive(node, "standstill_slip_std", config.standstill_slip_std);
    config.standing_slide_std = positive(node, "standing_slide_std", config.standing_slide_std);
    config.slide_speed = positive(node, "slide_speed", config.slide_speed);
    if (node["time_source"]) {
        const std::string source = node["time_source"].as<std::string>();
        if (source == "gateway") config.time_source = SlipFilterConfig::TimeSource::kGateway;
        else if (source == "model") config.time_source = SlipFilterConfig::TimeSource::kModel;
        else if (source == "oracle") config.time_source = SlipFilterConfig::TimeSource::kOracle;
        else throw std::runtime_error("slip_filter.time_source must be gateway, model or oracle");
    }
    config.history_span = positive(node, "history_span", config.history_span);
    return config;
}

SlipFilter::SlipFilter(const SlipFilterConfig& config, const MotorKinematics& kinematics,
                       const SpecificForceParameters& specific_force,
                       const SpecificForceParameters& imu_specific_force)
: config_(config),
  speed_per_rpm_(2.0 * kPi / 60.0 * kinematics.sprocket_radius / kinematics.gear_ratio),
  track_separation_(kinematics.track_separation),
  specific_force_model_(specific_force),
  imu_specific_force_model_(imu_specific_force),
  vibration_gain_(specific_force.vibration_gain),
  imu_vibration_gain_(imu_specific_force.vibration_gain),
  gyro_(config.history_span),
  acceleration_(config.history_span),
  states_(config.history_span)
{
}

std::optional<OracleSample> SlipFilter::sample(const ManagedMeasurement& measurement, int side) const
{
    const MeasurementTime& time = measurement.time;
    if (config_.time_source == SlipFilterConfig::TimeSource::kOracle) {
        return side < 0 ? time.sample : time.track_samples[static_cast<std::size_t>(side)];
    }
    if (config_.time_source == SlipFilterConfig::TimeSource::kGateway) return std::nullopt;
    const auto& delay = side < 0 ? time.delay : time.track_delays[static_cast<std::size_t>(side)];
    const auto& id = side < 0 ? time.sample_id : time.track_sample_ids[static_cast<std::size_t>(side)];
    if (!delay || !id) return std::nullopt;
    return OracleSample{time.gateway_stamp - delay->mean(), *id};
}

double SlipFilter::sampleTime(const ManagedMeasurement& measurement, const std::optional<OracleSample>& sample)
{
    if (config_.time_source == SlipFilterConfig::TimeSource::kGateway) return measurement.stamp();
    if (sample && std::isfinite(sample->stamp)) return sample->stamp;
    ++status_.missing_oracle;
    return measurement.stamp();
}

void SlipFilter::observe(const ManagedMeasurement& measurement, const PlanarHullState& state)
{
    const bool timed = config_.time_source != SlipFilterConfig::TimeSource::kGateway;  // by sampling time
    if (timed) states_.add(state);

    if (const auto* gyro = std::get_if<GyroscopeMeasurement>(&measurement.payload)) {
        gyro_.add(sampleTime(measurement, sample(measurement)), gyro->angular_velocity_z, gyro->variance);
    } else if (const auto* motor = std::get_if<MotorEncoderMeasurement>(&measurement.payload)) {
        // Every encoder update, also held ones. A track is new if fresh, or by sampling time if its sample is.
        const double left = speed_per_rpm_ * motor->left_rpm;
        const double right = speed_per_rpm_ * motor->right_rpm;
        std::array<bool, 2> fresh{};
        std::array<double, 2> stamps{measurement.stamp(), measurement.stamp()};
        for (std::size_t side = 0; side < 2; ++side) {
            const std::optional<OracleSample> track = sample(measurement, static_cast<int>(side));
            if (timed && track) {
                fresh[side] = !track_ids_[side] || track->id != *track_ids_[side];
                track_ids_[side] = track->id;
                if (std::isfinite(track->stamp)) stamps[side] = track->stamp;
            } else if (measurement.motor_telemetry) {
                const MotorSideTelemetry& telemetry = side == 0 ? measurement.motor_telemetry->left
                                                                : measurement.motor_telemetry->right;
                fresh[side] = telemetry.encoder_fresh;
                if (timed && fresh[side]) ++status_.missing_oracle;
            }
            if (timed && fresh[side]) {
                encoder_stamp_ = std::isfinite(encoder_stamp_) ? std::max(encoder_stamp_, stamps[side]) : stamps[side];
            }
        }
        if (fresh[0]) {
            left_change_ = left - left_;
            left_change_stamp_ = stamps[0];
        }
        if (fresh[1]) {
            right_change_ = right - right_;
            right_change_stamp_ = stamps[1];
        }
        left_ = left;
        right_ = right;
        // Encoder noise: configured, or the manager's without its stale term.
        if (config_.encoder_std > 0.0) {
            encoder_variance_ = config_.encoder_std * config_.encoder_std;
            encoder_mean_variance_ = 0.5 * encoder_variance_;
        } else {
            encoder_variance_ = speed_per_rpm_ * speed_per_rpm_ * std::min(motor->left_rpm_variance, motor->right_rpm_variance);
            encoder_mean_variance_ = speed_per_rpm_ * speed_per_rpm_ * 0.25 * (motor->left_rpm_variance + motor->right_rpm_variance);
        }
    } else if (const auto* force = std::get_if<SpecificForceMeasurement>(&measurement.payload)) {
        addAcceleration(sampleTime(measurement, sample(measurement)), *force, specific_force_model_,
                        vibration_gain_, state);
    } else if (const auto* imu = std::get_if<ImuSpecificForceMeasurement>(&measurement.payload)) {
        addAcceleration(sampleTime(measurement, sample(measurement)), *imu, imu_specific_force_model_,
                        imu_vibration_gain_, state);
    }
}

void SlipFilter::addAcceleration(double stamp, const SpecificForceMeasurement& measurement,
                                 const SpecificForceModel& model, double vibration_gain, const PlanarHullState& state)
{
    const double vibration = vibration_gain * 0.5 * (std::abs(left_) + std::abs(right_));
    if (config_.time_source == SlipFilterConfig::TimeSource::kGateway) {
        // Speed change since the previous sample (in arrival order) and its noise.
        if (std::isfinite(last_acceleration_stamp_) && stamp > last_acceleration_stamp_) {
            const double dt = stamp - last_acceleration_stamp_;
            const double acceleration = model.forwardAcceleration(state.mean, measurement);
            const double relative = config_.accel_relative_error * acceleration;
            accelerometer_change_ += acceleration * dt;
            accelerometer_variance_ += (measurement.variance + vibration * vibration + relative * relative) * dt * dt;
            has_acceleration_ = true;
        }
        last_acceleration_stamp_ = stamp;
        return;
    }
    // By sampling time, gravity and rotation from the state then.
    if (started_ && stamp <= integrated_until_) ++status_.late_samples;
    const double acceleration = model.forwardAcceleration(states_.at(stamp), measurement);
    const double relative = config_.accel_relative_error * acceleration;
    acceleration_.add(stamp, acceleration, measurement.variance + vibration * vibration + relative * relative);
}

void SlipFilter::integrateAcceleration(double to)
{
    // Each sample holds back to the previous one; up to the latest sample, from where the previous estimate
    // ended (a late sample does not open a gap, its value is not used).
    accelerometer_change_ = accelerometer_variance_ = 0.0;
    has_acceleration_ = false;
    if (acceleration_.empty()) return;
    const double end = std::min(to, acceleration_.latest());
    const auto& samples = acceleration_.samples();
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const double dt = std::min(samples[i].stamp, end) - std::max(samples[i - 1].stamp, integrated_until_);
        if (dt <= 0.0) continue;
        accelerometer_change_ += samples[i].value * dt;
        accelerometer_variance_ += samples[i].variance * dt * dt;
        has_acceleration_ = true;
    }
    integrated_until_ = std::max(integrated_until_, end);
}

SlipEstimate SlipFilter::estimate(double output_stamp, const PlanarHullState& state)
{
    // Estimate time: the encoder message, or by sampling time its latest track sample (else the latest
    // accelerometer sample: held or repeated speeds hold up to it).
    double stamp = output_stamp;
    if (config_.time_source != SlipFilterConfig::TimeSource::kGateway) {
        states_.add(state);
        stamp = std::isfinite(encoder_stamp_) ? encoder_stamp_
                : acceleration_.empty()       ? stamp_
                                              : acceleration_.latest();
        if (started_) stamp = std::max(stamp, stamp_);
        encoder_stamp_ = std::numeric_limits<double>::quiet_NaN();
    }
    if (config_.time_source != SlipFilterConfig::TimeSource::kGateway) {
        if (!started_) integrated_until_ = stamp;
        integrateAcceleration(stamp);
    }
    const double encoder_speed = 0.5 * (left_ + right_);
    // Stale-side noise after recent encoder changes.
    const double stale_left = stamp - left_change_stamp_ < config_.stale_time ? left_change_ * left_change_ : 0.0;
    const double stale_right = stamp - right_change_stamp_ < config_.stale_time ? right_change_ * right_change_ : 0.0;
    if (!started_) {
        // Start: both tracks grip.
        started_ = true;
        stamp_ = stamp;
        for (Mode& mode : modes_) {
            mode.mean.setZero();
            mode.covariance = config_.grip_std * config_.grip_std * Eigen::Matrix2d::Identity();
        }
        probability_.fill(kMinimumProbability);
        probability_[0] = 1.0 - 3.0 * kMinimumProbability;
        previous_encoder_speed_ = encoder_speed;
        accelerometer_change_ = accelerometer_variance_ = 0.0;
        has_acceleration_ = false;
    }
    const double dt = std::max(0.0, stamp - stamp_);
    stamp_ = stamp;
    mix(dt, state);

    // Common change: encoder - accelerometer speed change = change of (s_L + s_R) / 2.
    const bool has_common = has_acceleration_;
    const double common_change = (encoder_speed - previous_encoder_speed_) - accelerometer_change_;
    const double common_noise = accelerometer_variance_ + 2.0 * encoder_mean_variance_ +
                                0.25 * (stale_left + stale_right) + 1.0e-6;
    status_.common_change_measurement =
        has_common ? common_change : std::numeric_limits<double>::quiet_NaN();

    // Standstill: standing tracks, quiet accelerometers.
    recent_changes_.push_back({stamp, accelerometer_change_, accelerometer_variance_});
    while (recent_changes_.front().stamp < stamp - config_.quiet_time) recent_changes_.pop_front();
    double quiet_change = 0.0, quiet_variance = 0.0;
    bool steps_quiet = true;
    for (const Change& c : recent_changes_) {
        quiet_change += c.change;
        quiet_variance += c.variance;
        steps_quiet = steps_quiet && std::abs(c.change) < 3.0 * std::sqrt(c.variance) + 0.005;
    }
    const bool standing = std::abs(left_) < config_.standing_speed && std::abs(right_) < config_.standing_speed;
    const bool quiet = std::abs(quiet_change) < 3.0 * std::sqrt(quiet_variance) + 0.01;
    const bool standstill = standing && recent_changes_.front().stamp <= stamp - 0.5 * config_.quiet_time && quiet;
    // Slow tracks do not confirm grip while the accelerometer moves (each step, or an impact and a slide that
    // cancel in the sum).
    const bool slow = std::abs(left_) < config_.slide_speed && std::abs(right_) < config_.slide_speed;
    const bool sliding = slow && !(quiet && steps_quiet);
    previous_encoder_speed_ = encoder_speed;
    accelerometer_change_ = accelerometer_variance_ = 0.0;
    has_acceleration_ = false;

    // Differential: (v_R - v_L) - B (gyro - bias) = s_R - s_L.
    double gyro_sum = 0.0, gyro_noise = 0.0;
    int gyro_count = 0;
    for (const TimedSensorHistory::Sample& sample : gyro_.samples()) {
        if (sample.stamp > stamp - config_.gyro_window && sample.stamp <= stamp) {
            gyro_sum += sample.value;
            gyro_noise += sample.variance;
            ++gyro_count;
        }
    }
    const double b = track_separation_;
    const bool has_differential = gyro_count > 0;
    const double differential = has_differential
        ? (right_ - left_) - b * (gyro_sum / gyro_count - state.mean[kGyroBiasZ]) : 0.0;
    const double differential_noise = has_differential
        ? 2.0 * encoder_variance_ + b * b * gyro_noise / (gyro_count * gyro_count) +
              stale_left + stale_right + 1.0e-8
        : 0.0;
    status_.differential_measurement =
        has_differential ? differential : std::numeric_limits<double>::quiet_NaN();

    const Eigen::RowVector2d common_row(0.5, 0.5);
    const Eigen::RowVector2d differential_row(-1.0, 1.0);
    std::array<double, kModes> log_likelihood{};
    for (std::size_t j = 0; j < kModes; ++j) {
        Mode& mode = modes_[j];
        const Eigen::Vector2d before = mode.mean;
        Eigen::Matrix2d noise;
        propagate(j, dt, noise);

        // Common change measures this step's process noise w.
        if (has_common) {
            const double innovation = common_change - common_row.dot(mode.mean - before);
            const double s = common_row.dot(noise * common_row.transpose()) + common_noise;
            const Eigen::Vector2d gain = noise * common_row.transpose() / s;
            mode.mean += gain * innovation;
            mode.covariance += noise - gain * common_row * noise;
            log_likelihood[j] += logNormal(innovation, s);
        } else {
            mode.covariance += noise;
        }

        if (standstill) {
            // Standstill: both slips ~0.
            const Eigen::Matrix2d r = config_.standstill_slip_std * config_.standstill_slip_std * Eigen::Matrix2d::Identity();
            const Eigen::Matrix2d s = mode.covariance + r;
            const Eigen::Matrix2d gain = mode.covariance * s.inverse();
            const Eigen::Vector2d innovation = -mode.mean;
            log_likelihood[j] += -0.5 * (std::log((2.0 * kPi) * (2.0 * kPi) * s.determinant()) +
                                         innovation.dot(s.inverse() * innovation));
            mode.mean += gain * innovation;
            mode.covariance = (Eigen::Matrix2d::Identity() - gain) * mode.covariance;
        }

        if (has_differential) {
            const double innovation = differential - differential_row.dot(mode.mean);
            const double s = differential_row.dot(mode.covariance * differential_row.transpose()) + differential_noise;
            const Eigen::Vector2d gain = mode.covariance * differential_row.transpose() / s;
            mode.mean += gain * innovation;
            mode.covariance -= gain * differential_row * mode.covariance;
            mode.covariance = 0.5 * (mode.covariance + mode.covariance.transpose());
            log_likelihood[j] += logNormal(innovation, s);
        }
    }

    // Mode probabilities.
    const double best = *std::max_element(log_likelihood.begin(), log_likelihood.end());
    double total = 0.0;
    std::array<double, kModes> posterior{};
    for (std::size_t j = 0; j < kModes; ++j) {
        posterior[j] = probability_[j] * std::exp(log_likelihood[j] - best);
        total += posterior[j];
    }
    if (total > 0.0 && std::isfinite(total)) {
        double sum = 0.0;
        for (std::size_t j = 0; j < kModes; ++j) {
            probability_[j] = std::max(posterior[j] / total, kMinimumProbability);
            sum += probability_[j];
        }
        for (double& p : probability_) p /= sum;
    }

    // Moment-matched output.
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (std::size_t j = 0; j < kModes; ++j) mean += probability_[j] * modes_[j].mean;
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    for (std::size_t j = 0; j < kModes; ++j) {
        const Eigen::Vector2d spread = modes_[j].mean - mean;
        covariance += probability_[j] * (modes_[j].covariance + spread * spread.transpose());
    }
    covariance += probability_[3] * config_.common_slip_std * config_.common_slip_std * Eigen::Matrix2d::Ones();
    if (sliding) covariance += config_.standing_slide_std * config_.standing_slide_std * Eigen::Matrix2d::Ones();

    SlipEstimate estimate;
    estimate.stamp = output_stamp;
    estimate.source = SlipSource::kFilter;
    estimate.left_velocity_mean = mean.x();
    estimate.right_velocity_mean = mean.y();
    estimate.left_velocity_variance = covariance(0, 0);
    estimate.right_velocity_variance = covariance(1, 1);
    for (std::size_t j = 0; j < kModes; ++j) {
        if (slips(j, 0)) estimate.left_probability += probability_[j];
        if (slips(j, 1)) estimate.right_probability += probability_[j];
    }
    status_.mode_probability = probability_;
    return estimate;
}

void SlipFilter::mix(double dt, const PlanarHullState& state)
{
    // Per-track grip/slip switching, easier into slip when moving uphill.
    const double uphill = std::sin(state.mean[kYawHull]) * std::sin(state.mean[kHullInclination]);
    std::array<double, 2> onset{}, end{};
    const double speeds[2] = {left_, right_};
    for (std::size_t side = 0; side < 2; ++side) {
        const double climb = speeds[side] * uphill;
        double factor = 1.0;
        if (climb > config_.uphill_speed) factor = config_.uphill_factor;
        else if (climb < -config_.uphill_speed) factor = 1.0 / config_.uphill_factor;
        onset[side] = 1.0 - std::exp(-config_.slip_onset_rate * factor * dt);
        end[side] = 1.0 - std::exp(-config_.slip_end_rate / factor * dt);
    }
    auto track = [&](std::size_t side, bool from_slip, bool to_slip) {
        if (from_slip) return to_slip ? 1.0 - end[side] : end[side];
        return to_slip ? onset[side] : 1.0 - onset[side];
    };
    double transition[kModes][kModes];
    for (std::size_t i = 0; i < kModes; ++i) {
        for (std::size_t j = 0; j < kModes; ++j) {
            transition[i][j] = track(0, slips(i, 0), slips(j, 0)) * track(1, slips(i, 1), slips(j, 1));
        }
    }
    // Both tracks into slip at once (the same slippery surface).
    const double common_onset = 1.0 - std::exp(-config_.common_slip_onset_rate * dt);
    transition[0][3] += common_onset * transition[0][0];
    transition[0][0] *= 1.0 - common_onset;

    std::array<double, kModes> predicted{};
    std::array<Mode, kModes> mixed{};
    for (std::size_t j = 0; j < kModes; ++j) {
        std::array<double, kModes> weight{};
        for (std::size_t i = 0; i < kModes; ++i) {
            weight[i] = transition[i][j] * probability_[i];
            predicted[j] += weight[i];
        }
        if (predicted[j] <= 0.0) {
            mixed[j] = modes_[j];
            continue;
        }
        for (std::size_t i = 0; i < kModes; ++i) mixed[j].mean += weight[i] / predicted[j] * modes_[i].mean;
        for (std::size_t i = 0; i < kModes; ++i) {
            const Eigen::Vector2d spread = modes_[i].mean - mixed[j].mean;
            mixed[j].covariance += weight[i] / predicted[j] * (modes_[i].covariance + spread * spread.transpose());
        }
    }
    modes_ = mixed;
    probability_ = predicted;
}

void SlipFilter::propagate(std::size_t mode, double dt, Eigen::Matrix2d& noise)
{
    // Gripping track: fast decay to 0; slipping track: slow random walk.
    noise.setZero();
    Eigen::Vector2d decay;
    for (std::size_t side = 0; side < 2; ++side) {
        const bool slipping = slips(mode, side);
        const double tau = slipping ? config_.slip_time_constant : config_.grip_time_constant;
        const double stationary = slipping ? config_.slip_rate_std * config_.slip_rate_std * tau / 2.0
                                           : config_.grip_std * config_.grip_std;
        decay[side] = std::exp(-dt / tau);
        noise(side, side) = stationary * (1.0 - decay[side] * decay[side]);
    }
    Mode& m = modes_[mode];
    m.mean = decay.cwiseProduct(m.mean);
    m.covariance = decay.asDiagonal() * m.covariance * decay.asDiagonal();
}

} // namespace crawler_estimator
