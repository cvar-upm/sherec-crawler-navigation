// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/estimator_pipeline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>

#include "crawler_estimator_core/hardware_timing_model.hpp"
#include "crawler_estimator_core/inclinometer_model.hpp"
#include "crawler_estimator_core/sequential_ekf_estimator.hpp"

namespace crawler_estimator
{

namespace
{

double square(double x)
{
    return x * x;
}

// Not a duplicate, not out of order.
std::unique_ptr<EstimatorBackend> makeBackend(const EstimatorSetup& setup)
{
    if (setup.backend == EstimatorSetup::BackendKind::kFixedLag) {
        return std::make_unique<FixedLagEstimator>(
            setup.fixed_lag, setup.process_noise, setup.kinematics, setup.specific_force, setup.specific_force_gate,
            setup.specific_force_gate_patience, setup.imu_specific_force, setup.turn_slide);
    }
    return std::make_unique<SequentialEkfEstimator>(
        PlanarHullEkf(setup.process_noise, setup.kinematics, setup.specific_force, setup.specific_force_gate,
                      setup.specific_force_gate_patience, setup.imu_specific_force, setup.turn_slide));
}

// Time offset prior and random walk from a hardware timing file: per group the largest of its channels,
// relative to the IMU's.
void timeOffsetsFromTiming(const HardwareTimingConfig& timing, bool prior, bool walk, TimeOffsetConfig& offsets)
{
    const auto largest = [&timing](std::initializer_list<std::size_t> channels, double ChannelTiming::*value) {
        double result = 0.0;
        for (const std::size_t channel : channels) result = std::max(result, timing.channels[channel].*value);
        return result;
    };
    const std::initializer_list<std::size_t> groups[kTimeOffsetCount] = {{2, 3}, {4}, {5}};
    for (std::size_t i = 0; i < kTimeOffsetCount; ++i) {
        if (prior) {
            offsets.prior_std[i] = std::hypot(largest(groups[i], &ChannelTiming::offset_std),
                                              largest({0, 1}, &ChannelTiming::offset_std));
        }
        if (walk) {
            offsets.walk_std[i] = std::hypot(largest(groups[i], &ChannelTiming::offset_walk),
                                             largest({0, 1}, &ChannelTiming::offset_walk));
        }
    }
}

bool usable(const ManagedMeasurement& measurement)
{
    return !measurement.duplicate && !measurement.out_of_order;
}

} // namespace

EstimatorSetup parseEstimatorSetup(const YAML::Node& config, const std::string& base_directory)
{
    EstimatorSetup setup;

    // Keys moved to measurement_manager.
    static const std::array<std::pair<const char*, const char*>, 7> moved{{
        {"measurement_noise", "measurement_manager.noise"},
        {"inclinometer_source", "measurement_manager.inclinometer_source"},
        {"imu_rpy_deg", "measurement_manager.imu_rpy_deg"},
        {"inclinometer_rpy_deg", "measurement_manager.inclinometer_rpy_deg"},
        {"left_motor_sign", "measurement_manager.left_motor_sign"},
        {"right_motor_sign", "measurement_manager.right_motor_sign"},
        {"motor_hold_timeout", "measurement_manager.motor_hold_timeout"},
    }};
    for (const auto& [old_key, new_key] : moved) {
        if (config[old_key]) {
            throw std::runtime_error(std::string(old_key) + " moved to " + new_key);
        }
    }
    setup.measurement = parseMeasurementManagerConfig(config["measurement_manager"]);

    if (config["track_separation"]) setup.kinematics.track_separation = config["track_separation"].as<double>();
    if (config["gear_ratio"]) setup.kinematics.gear_ratio = config["gear_ratio"].as<double>();
    if (config["sprocket_radius"]) setup.kinematics.sprocket_radius = config["sprocket_radius"].as<double>();
    if (config["slip_yaw_rate_ratio"]) setup.kinematics.slip_yaw_rate_ratio = config["slip_yaw_rate_ratio"].as<double>();
    if (config["encoder_velocity_window"]) {
        setup.kinematics.encoder_velocity_window = config["encoder_velocity_window"].as<double>();
        if (!std::isfinite(setup.kinematics.encoder_velocity_window) || setup.kinematics.encoder_velocity_window < 0.0) {
            throw std::runtime_error("encoder_velocity_window must be finite and non-negative");
        }
    }

    if (const auto process_noise = config["process_noise"]) {
        if (process_noise["forward_acceleration_std"]) {
            throw std::runtime_error("process_noise.forward_acceleration_std was replaced by forward_jerk_std "
                                     "(the forward acceleration is now a state)");
        }
        if (process_noise["lateral_creep_std"]) {
            throw std::runtime_error("process_noise.lateral_creep_std was replaced by turn_slide_std "
                                     "(per turned angle, m/sqrt(rad))");
        }
        ProcessNoise& noise = setup.process_noise;
        noise.forward_jerk_std = process_noise["forward_jerk_std"].as<double>();
        noise.yaw_acceleration_std = process_noise["yaw_acceleration_std"].as<double>();
        noise.gyro_bias_walk_std = process_noise["gyro_bias_walk_std"].as<double>();
        noise.inclination_walk_std = process_noise["inclination_walk_std"].as<double>();
        if (process_noise["turn_slide_std"]) noise.turn_slide_std = process_noise["turn_slide_std"].as<double>();
        if (noise.forward_jerk_std <= 0.0 || noise.yaw_acceleration_std <= 0.0 ||
            noise.gyro_bias_walk_std <= 0.0 || noise.inclination_walk_std <= 0.0 || !(noise.turn_slide_std >= 0.0)) {
            throw std::runtime_error("Invalid process noise configuration");
        }
    }

    if (const auto slide = config["turn_slide"]) {
        if (slide["along"]) setup.turn_slide.along = slide["along"].as<double>();
        if (slide["across"]) setup.turn_slide.across = slide["across"].as<double>();
        if (slide["rate_deadband"]) setup.turn_slide.rate_deadband = slide["rate_deadband"].as<double>();
        if (!(setup.turn_slide.along >= 0.0) || !(setup.turn_slide.across >= 0.0) ||
            !(setup.turn_slide.rate_deadband >= 0.0)) {
            throw std::runtime_error("turn_slide.along, across and rate_deadband must be non-negative");
        }
    }

    // Accelerometer model keys.
    auto sensorModel = [](const YAML::Node& sf, const std::string& key, SpecificForceParameters& parameters) {
        if (sf["gravity"]) parameters.gravity = sf["gravity"].as<double>();
        if (sf["vibration_gain"]) parameters.vibration_gain = sf["vibration_gain"].as<double>();
        if (sf["filter_tau"]) {
            parameters.filter_tau = sf["filter_tau"].as<double>();
            if (!std::isfinite(parameters.filter_tau) || parameters.filter_tau < 0.0) {
                throw std::runtime_error(key + ".filter_tau must be finite and non-negative");
            }
        }
        if (const auto p = sf["sensor_position"]) {
            if (!p.IsSequence() || p.size() != 3) {
                throw std::runtime_error(key + ".sensor_position must be a list of 3 values");
            }
            parameters.sensor_position = Eigen::Vector3d(p[0].as<double>(), p[1].as<double>(), p[2].as<double>());
        }
    };
    if (const auto sf = config["specific_force"]) {
        if (sf["forward_acceleration_std"]) {
            throw std::runtime_error("specific_force.forward_acceleration_std was removed "
                                     "(the forward acceleration is now a state)");
        }
        sensorModel(sf, "specific_force", setup.specific_force);
        if (sf["gate"]) setup.specific_force_gate = sf["gate"].as<double>();
        if (sf["gate_patience"]) setup.specific_force_gate_patience = sf["gate_patience"].as<int>();
    }
    setup.specific_force.half_track_separation = 0.5 * setup.kinematics.track_separation;
    // IMU accelerometer model (default: the inclinometer's).
    setup.imu_specific_force = setup.specific_force;
    setup.imu_specific_force.filter_tau = 0.0;  // a different sensor
    if (config["estimator_backend"]) {
        const std::string kind = config["estimator_backend"].as<std::string>();
        if (kind == "sequential_ekf") setup.backend = EstimatorSetup::BackendKind::kSequentialEkf;
        else if (kind == "fixed_lag") setup.backend = EstimatorSetup::BackendKind::kFixedLag;
        else throw std::runtime_error("estimator_backend must be sequential_ekf or fixed_lag");
    }
    if (const auto lag = config["fixed_lag"]) {
        if (lag["clone_period"]) setup.fixed_lag.clone_period = lag["clone_period"].as<double>();
        if (lag["clones"]) setup.fixed_lag.clones = lag["clones"].as<int>();
        if (lag["collapse_span"]) setup.fixed_lag.collapse_span = lag["collapse_span"].as<double>();
        if (!(setup.fixed_lag.clone_period > 0.0) || setup.fixed_lag.clones < 1 ||
            !(setup.fixed_lag.collapse_span >= 0.0)) {
            throw std::runtime_error("fixed_lag: clone_period must be > 0, clones >= 1 and collapse_span >= 0");
        }
    }
    // Time offsets: values, or from the hardware timing file.
    bool offset_prior = false;
    bool offset_walk = false;
    double max_walk_std = std::numeric_limits<double>::infinity();
    if (const auto offsets = config["fixed_lag"] ? config["fixed_lag"]["time_offsets"] : YAML::Node()) {
        TimeOffsetConfig& time_offsets = setup.fixed_lag.time_offsets;
        if (offsets["enabled"]) time_offsets.enabled = offsets["enabled"].as<bool>();
        if (offsets["max_walk_std"]) max_walk_std = offsets["max_walk_std"].as<double>();
        for (const auto& [key, values, given] : {std::tuple{"prior_std", &time_offsets.prior_std, &offset_prior},
                                                 std::tuple{"walk_std", &time_offsets.walk_std, &offset_walk}}) {
            if (!offsets[key]) continue;
            const auto list = offsets[key].as<std::vector<double>>();
            if (list.size() != kTimeOffsetCount) {
                throw std::runtime_error(std::string("fixed_lag.time_offsets.") + key +
                                         ": inclinometer, left motor, right motor");
            }
            std::copy(list.begin(), list.end(), values->begin());
            *given = true;
        }
        if (!(max_walk_std >= 0.0)) throw std::runtime_error("fixed_lag.time_offsets.max_walk_std must be >= 0");
    }
    YAML::Node delay_model = config["delay_model"] ? YAML::Clone(config["delay_model"]) : YAML::Node();
    const std::string delay_type = delay_model && delay_model["type"] ? delay_model["type"].as<std::string>() : "";
    const bool hardware = delay_type == "hardware" || delay_type == "learned";
    if (setup.fixed_lag.time_offsets.enabled && hardware) delay_model["offset_std"] = "imu";
    setup.delay_model = parseDelayModel(delay_model, base_directory);
    if (const auto estimation = config["time_offset_estimation"]) {
        TimeOffsetEstimatorConfig& offsets = setup.time_offset_estimation;
        if (estimation["enabled"]) offsets.enabled = estimation["enabled"].as<bool>();
        if (estimation["window"]) offsets.window = estimation["window"].as<double>();
        if (estimation["range"]) offsets.range = estimation["range"].as<double>();
        if (estimation["step"]) offsets.step = estimation["step"].as<double>();
        if (estimation["update_period"]) offsets.update_period = estimation["update_period"].as<double>();
        bool prior_given = false;
        if (estimation["prior_std"]) {
            const auto list = estimation["prior_std"].as<std::vector<double>>();
            if (list.size() != kOffsetGroupCount) {
                throw std::runtime_error("time_offset_estimation.prior_std: inclinometer, left motor, right motor");
            }
            std::copy(list.begin(), list.end(), offsets.prior_std.begin());
            prior_given = true;
        }
        if (offsets.enabled) {
            if (setup.delay_model.type != DelayModelSetup::Type::kStatic && !setup.delay_model.hasTiming()) {
                throw std::runtime_error("time_offset_estimation needs a static, hardware or learned delay_model");
            }
            if (setup.fixed_lag.time_offsets.enabled) {
                throw std::runtime_error("time_offset_estimation and fixed_lag.time_offsets exclude each other");
            }
            if (!prior_given && hardware) {
                TimeOffsetConfig from_timing;
                timeOffsetsFromTiming(
                    parseHardwareTimingConfig(setup.delay_model.config["timing"], setup.delay_model.config), true,
                    false, from_timing);
                // At least a few ms: the hardware spread of the median is no bound on a model error.
                for (std::size_t i = 0; i < kOffsetGroupCount; ++i) {
                    offsets.prior_std[i] = std::max(from_timing.prior_std[i], 0.005);
                }
            }
        }
    }
    if (setup.fixed_lag.time_offsets.enabled) {
        TimeOffsetConfig& time_offsets = setup.fixed_lag.time_offsets;
        if (setup.backend != EstimatorSetup::BackendKind::kFixedLag) {
            throw std::runtime_error("fixed_lag.time_offsets needs estimator_backend: fixed_lag");
        }
        if (!offset_prior || !offset_walk) {
            if (!hardware) {
                throw std::runtime_error("fixed_lag.time_offsets: prior_std and walk_std, or a hardware delay_model");
            }
            timeOffsetsFromTiming(parseHardwareTimingConfig(setup.delay_model.config["timing"], setup.delay_model.config),
                                  !offset_prior, !offset_walk, time_offsets);
        }
        for (double& walk : time_offsets.walk_std) walk = std::min(walk, max_walk_std);
    }
    if (setup.delay_model.type != DelayModelSetup::Type::kNone &&
        setup.backend != EstimatorSetup::BackendKind::kFixedLag) {
        throw std::runtime_error("delay_model needs estimator_backend: fixed_lag");
    }
    if (const auto sf = config["imu_specific_force"]) {
        sensorModel(sf, "imu_specific_force", setup.imu_specific_force);
        if (sf["bias_time_constant"]) {
            setup.imu_bias_time_constant = sf["bias_time_constant"].as<double>();
            if (!std::isfinite(setup.imu_bias_time_constant) || setup.imu_bias_time_constant < 0.0) {
                throw std::runtime_error("imu_specific_force.bias_time_constant must be finite and non-negative");
            }
        }
    }

    if (config["zero_yaw_rate_std"]) {
        setup.zero_yaw_rate_std = config["zero_yaw_rate_std"].as<double>();
        if (!std::isfinite(setup.zero_yaw_rate_std) || setup.zero_yaw_rate_std < 0.0) {
            throw std::runtime_error("zero_yaw_rate_std must be finite and non-negative");
        }
    }

    if (config["initial_inclination_deg"]) {
        setup.initial_inclination = config["initial_inclination_deg"].as<double>() * kPi / 180.0;
    }
    if (config["initial_position_std"]) {
        setup.initial_position_std = config["initial_position_std"].as<double>();
        if (!std::isfinite(setup.initial_position_std) || setup.initial_position_std < 0.0) {
            throw std::runtime_error("initial_position_std must be finite and non-negative");
        }
    }
    if (config["hull_heading_deg"]) {
        setup.hull_reference.heading = config["hull_heading_deg"].as<double>() * kPi / 180.0;
    }
    setup.slip_detector = parseSlipDetectorConfig(config["slip_detector"]);
    setup.slip_filter = parseSlipFilterConfig(config["slip_filter"]);
    setup.context = parseContextConfig(config["context"]);
    if (config["slip_estimator"]) {
        const std::string kind = config["slip_estimator"].as<std::string>();
        if (kind == "none") setup.slip_estimator = EstimatorSetup::SlipEstimatorKind::kNone;
        else if (kind == "detector") setup.slip_estimator = EstimatorSetup::SlipEstimatorKind::kDetector;
        else if (kind == "filter") setup.slip_estimator = EstimatorSetup::SlipEstimatorKind::kFilter;
        else throw std::runtime_error("slip_estimator must be none, detector or filter");
    }
    if (setup.slip_estimator != EstimatorSetup::SlipEstimatorKind::kNone && !setup.measurement.use_specific_force) {
        throw std::runtime_error("slip_estimator needs measurement_manager.inclinometer_source: specific_force");
    }
    if (const auto slip = config["slip_handling"]) {
        if (slip["mode"]) {
            const std::string mode = slip["mode"].as<std::string>();
            if (mode == "side") setup.slip_handling.mode = SlipHandling::Mode::kSide;
            else if (mode == "all") setup.slip_handling.mode = SlipHandling::Mode::kAll;
            else throw std::runtime_error("slip_handling.mode must be side or all");
        }
        if (slip["slipping_rpm_std"]) {
            throw std::runtime_error("slip_handling.slipping_rpm_std was replaced by "
                                     "slip_detector.unknown_slip_velocity_std [m/s]");
        }
    }
    return setup;
}

EstimatorPipeline::EstimatorPipeline(const EstimatorSetup& setup)
: setup_(setup),
  manager_(setup.measurement),
  backend_(makeBackend(setup)),
  imu_model_(setup.imu_specific_force),
  delay_provider_(makeDelayProvider(setup.delay_model))
{
    context_ = ContextEstimator(setup_.context);
    turn_slide_ = setup_.turn_slide;
    if (setup_.time_offset_estimation.enabled) {
        offset_estimator_ = std::make_unique<TimeOffsetEstimator>(setup_.time_offset_estimation, setup_.kinematics,
                                                                  setup_.specific_force.filter_tau);
    }
    if (setup_.slip_estimator == EstimatorSetup::SlipEstimatorKind::kDetector) {
        detector_ = std::make_shared<SlipDetector>(setup_.slip_detector, setup_.kinematics, setup_.specific_force,
                                                   setup_.imu_specific_force);
        slip_estimator_ = detector_;
    } else if (setup_.slip_estimator == EstimatorSetup::SlipEstimatorKind::kFilter) {
        filter_estimator_ = std::make_shared<SlipFilter>(setup_.slip_filter, setup_.kinematics, setup_.specific_force,
                                                         setup_.imu_specific_force);
        slip_estimator_ = filter_estimator_;
    }
}

bool EstimatorPipeline::update()
{
    std::vector<ManagedMeasurement> batch = manager_.takeReady();
    if (batch.empty()) {
        return false;
    }
    // The delay model first: it must not see the oracle.
    if (delay_provider_) {
        for (auto& measurement : batch) annotateTiming(*delay_provider_, measurement);
    }
    if (timing_oracle_) {
        for (auto& measurement : batch) timing_oracle_->annotate(measurement);
    }
    if (measurement_observer_) {
        for (const auto& measurement : batch) measurement_observer_(measurement);
    }

    if (!initialized_) {
        // Start at the first attitude sample (yaw from gravity).
        const auto first_attitude = std::find_if(batch.begin(), batch.end(), [](const ManagedMeasurement& m) {
            return usable(m) && (m.kind() == MeasurementKind::kInclinometer ||
                                 m.kind() == MeasurementKind::kSpecificForce);
        });
        if (first_attitude == batch.end()) {
            return false;
        }
        if (const auto* force = std::get_if<SpecificForceMeasurement>(&first_attitude->payload)) {
            initializeFrom(first_attitude->stamp(), InclinometerModel::yawFromDirection(force->specific_force));
        } else {
            initializeFrom(first_attitude->stamp(),
                           InclinometerModel::yawFromMeasurement(std::get<InclinometerMeasurement>(first_attitude->payload)));
        }
    }

    for (const auto& measurement : batch) {
        process(measurement);
    }
    return true;
}

// Initial state; `yaw` empty on a floor or ceiling.
void EstimatorPipeline::initializeFrom(double stamp, const std::optional<double>& yaw)
{
    StateVector mean = StateVector::Zero();
    mean[kHullInclination] = setup_.initial_inclination;

    double yaw_std = 30.0 * kPi / 180.0;
    if (yaw) {
        mean[kYawHull] = *yaw;
        yaw_std = 5.0 * kPi / 180.0;
    }

    StateCovariance covariance = StateCovariance::Zero();
    covariance(kXHull, kXHull) = square(setup_.initial_position_std);
    covariance(kYHull, kYHull) = square(setup_.initial_position_std);
    covariance(kYawHull, kYawHull) = square(yaw_std);
    covariance(kForwardVelocity, kForwardVelocity) = square(0.2);
    covariance(kForwardAcceleration, kForwardAcceleration) = square(0.5);
    covariance(kYawRate, kYawRate) = square(0.2);
    covariance(kGyroBiasZ, kGyroBiasZ) = square(0.05);
    covariance(kHullInclination, kHullInclination) = square(10.0 * kPi / 180.0);

    backend_->reset(stamp, mean, covariance);
    initialized_ = true;
    initial_yaw_ = yaw;

    // Starts at rest.
    manager_.startMotorHold(stamp);
}

void EstimatorPipeline::process(const ManagedMeasurement& sample)
{
    if (!usable(sample) || sample.stamp() + 1.0e-12 < backend_->state().stamp) {
        ++skipped_;
        return;
    }
    ManagedMeasurement measurement = sample;
    if (auto* imu = std::get_if<ImuSpecificForceMeasurement>(&measurement.payload)) {
        correctImuBias(*imu);
    }
    if (slip_estimator_) slip_estimator_->observe(measurement, backend_->state());
    if (offset_estimator_) {
        observeTiming(measurement);
        shiftByTimeOffsets(measurement);
    }

    if (measurement.kind() == MeasurementKind::kMotorEncoder) {
        processMotorEncoder(measurement);
    } else {
        count(measurement, backend_->process(measurement));
    }
    // Standing and quiet: not turning, else the gyro noise turns the state (and the turn slide slides). After each
    // gyro sample, which carries that noise.
    if (measurement.kind() == MeasurementKind::kGyroscope && setup_.zero_yaw_rate_std > 0.0 && standing_ &&
        imu_quiet_) {
        backend_->zeroYawRate(square(setup_.zero_yaw_rate_std));
    }
}

void EstimatorPipeline::count(const ManagedMeasurement& measurement, MeasurementResult result)
{
    switch (result) {
    case MeasurementResult::kApplied: break;
    case MeasurementResult::kGated:
        if (measurement.kind() == MeasurementKind::kImuSpecificForce) ++gated_imu_specific_force_;
        else ++gated_specific_force_;
        break;
    case MeasurementResult::kTooOld: ++too_old_; break;
    case MeasurementResult::kRepeated: ++repeated_; break;
    }
}

// IMU accelerometer bias: averaged at standstill, always subtracted.
void EstimatorPipeline::correctImuBias(ImuSpecificForceMeasurement& measurement)
{
    const double time_constant = setup_.imu_bias_time_constant;
    // Quiet accelerometer: the encoders still read standing when the robot starts to move (their speeds lag),
    // and that acceleration would go into the bias. Spread of the latest samples, free of attitude and bias.
    constexpr std::size_t kQuietSamples = 5;
    constexpr double kQuietStd = 0.1;  // [m/s^2] per axis
    recent_imu_.push_back(measurement.specific_force);
    if (recent_imu_.size() > kQuietSamples) recent_imu_.pop_front();
    Eigen::Vector3d mean = Eigen::Vector3d::Zero(), square = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d& f : recent_imu_) {
        mean += f;
        square += f.cwiseProduct(f);
    }
    mean /= static_cast<double>(recent_imu_.size());
    const Eigen::Vector3d variance = square / static_cast<double>(recent_imu_.size()) - mean.cwiseProduct(mean);
    const bool quiet = recent_imu_.size() == kQuietSamples && variance.maxCoeff() < kQuietStd * kQuietStd;
    imu_quiet_ = quiet;
    if (time_constant > 0.0 && standing_ && quiet) {
        // Standing: gravity only (not the state's speed and acceleration, which a wrong state would teach the bias).
        StateVector rest = backend_->state().mean;
        rest[kForwardVelocity] = rest[kForwardAcceleration] = rest[kYawRate] = 0.0;
        const Eigen::Vector3d residual = measurement.specific_force - imu_model_.predictMeasurement(rest);
        // Mean of the first samples, then a low-pass.
        const double dt = std::clamp(measurement.stamp - last_imu_bias_stamp_, 0.0, 0.1);
        const double weight = std::max(1.0 / static_cast<double>(++imu_bias_samples_), dt / time_constant);
        imu_bias_ += weight * (residual - imu_bias_);
        last_imu_bias_stamp_ = measurement.stamp;
    }
    measurement.specific_force -= imu_bias_;
}

void EstimatorPipeline::processMotorEncoder(ManagedMeasurement& managed)
{
    auto& measurement = std::get<MotorEncoderMeasurement>(managed.payload);
    last_encoder_ = measurement;
    if (slip_estimator_) {
        slip_estimate_ = slip_estimator_->estimate(measurement.stamp, backend_->state());
    } else {
        slip_estimate_ = SlipEstimate{};
        slip_estimate_.stamp = measurement.stamp;
    }
    if (offset_estimator_) observeTrackTiming(managed);
    observeContext(managed);
    // Standstill: standing tracks without slip.
    constexpr double kStandingRpm = 1.0;
    standing_ = !slip_estimate_.anySlipping() && std::abs(measurement.left_rpm) < kStandingRpm &&
                std::abs(measurement.right_rpm) < kStandingRpm;
    slip_left_ += slip_estimate_.leftSlipping();
    slip_right_ += slip_estimate_.rightSlipping();
    if (slip_estimate_.anySlipping() && setup_.slip_handling.mode == SlipHandling::Mode::kAll) {
        ++dropped_for_slip_;
        return;
    }
    // Ground speed = track speed - slip velocity.
    const double speed_per_rpm = 2.0 * kPi / 60.0 * setup_.kinematics.sprocket_radius / setup_.kinematics.gear_ratio;
    measurement.left_rpm -= slip_estimate_.left_velocity_mean / speed_per_rpm;
    measurement.right_rpm -= slip_estimate_.right_velocity_mean / speed_per_rpm;
    measurement.left_rpm_variance += slip_estimate_.left_velocity_variance / square(speed_per_rpm);
    measurement.right_rpm_variance += slip_estimate_.right_velocity_variance / square(speed_per_rpm);
    count(managed, backend_->process(managed));
}


namespace
{

// The gateway stamp minus the mean delay.
double sampleTime(const MeasurementTime& time, const std::shared_ptr<const DiscreteDelayDistribution>& delay)
{
    return time.gateway_stamp - (delay ? delay->mean() : 0.0);
}

} // namespace

void EstimatorPipeline::observeTiming(const ManagedMeasurement& measurement)
{
    if (measurement.origin != MeasurementOrigin::kSensor || measurement.repeated_values) return;
    const double time = sampleTime(measurement.time, measurement.time.delay);
    if (const auto* gyro = std::get_if<GyroscopeMeasurement>(&measurement.payload)) {
        offset_estimator_->addGyro(time, gyro->angular_velocity_z);
    } else if (const auto* imu = std::get_if<ImuSpecificForceMeasurement>(&measurement.payload)) {
        offset_estimator_->addImu(time, imu->specific_force, imu_model_.forwardAcceleration(state().mean, *imu));
        offset_estimator_->update(time);
    } else if (const auto* force = std::get_if<SpecificForceMeasurement>(&measurement.payload)) {
        offset_estimator_->addInclinometer(time, force->specific_force);
    }
}

// Raw track speeds (before the slip correction) and currents of a sensor report.
void EstimatorPipeline::observeContext(const ManagedMeasurement& measurement)
{
    if (!setup_.context.enabled || measurement.origin != MeasurementOrigin::kSensor || !measurement.motor_telemetry) {
        return;
    }
    const MotorTelemetry& telemetry = *measurement.motor_telemetry;
    if (!telemetry.left.current_valid || !telemetry.right.current_valid) return;
    const auto& encoder = std::get<MotorEncoderMeasurement>(measurement.payload);
    const double speed_per_rpm = 2.0 * kPi / 60.0 * setup_.kinematics.sprocket_radius / setup_.kinematics.gear_ratio;
    context_.observe(encoder.stamp, speed_per_rpm * encoder.left_rpm, speed_per_rpm * encoder.right_rpm,
                     telemetry.left.current, telemetry.right.current, backend_->state().mean[kYawRate],
                     slip_estimate_.anySlipping());
    TurnSlide slide = context_.turnSlide(setup_.turn_slide);
    if (slide.along != turn_slide_.along || slide.across != turn_slide_.across ||
        slide.noise_scale != turn_slide_.noise_scale) {
        turn_slide_ = slide;
        backend_->setTurnSlide(turn_slide_);
    }
}

// Raw track speeds (before the slip correction) of the tracks with a new sample.
void EstimatorPipeline::observeTrackTiming(const ManagedMeasurement& measurement)
{
    if (measurement.origin != MeasurementOrigin::kSensor || !measurement.motor_telemetry) return;
    const auto& encoder = std::get<MotorEncoderMeasurement>(measurement.payload);
    const double speed_per_rpm = 2.0 * kPi / 60.0 * setup_.kinematics.sprocket_radius / setup_.kinematics.gear_ratio;
    const MotorSideTelemetry* sides[2] = {&measurement.motor_telemetry->left, &measurement.motor_telemetry->right};
    const double rpm[2] = {encoder.left_rpm, encoder.right_rpm};
    const bool slipping[2] = {slip_estimate_.leftSlipping(), slip_estimate_.rightSlipping()};
    for (std::size_t i = 0; i < 2; ++i) {
        if (!sides[i]->encoder_new) continue;
        offset_estimator_->addTrack(i == 0 ? TrackSide::kLeft : TrackSide::kRight,
                                    sampleTime(measurement.time, measurement.time.track_delays[i]),
                                    speed_per_rpm * rpm[i], slipping[i]);
    }
}

// The PDFs of the inclinometer and the motors move by their offsets (a later sampling time is a longer delay)
// and widen by the offsets' std (three points: mean and variance kept).
void EstimatorPipeline::shiftByTimeOffsets(ManagedMeasurement& measurement) const
{
    const auto shift = [this](std::shared_ptr<const DiscreteDelayDistribution>& delay, std::size_t group) {
        if (!delay) return;
        constexpr double kNarrow = 5e-4;  // [s] spreads below this only shift
        const double offset = offset_estimator_->offset(group);
        const double spread = std::sqrt(3.0) * offset_estimator_->std(group);
        std::vector<DelayHypothesis> hypotheses;
        for (const DelayHypothesis& h : delay->hypotheses()) {
            if (spread < kNarrow) {
                hypotheses.push_back({std::max(0.0, h.delay + offset), h.probability});
                continue;
            }
            hypotheses.push_back({std::max(0.0, h.delay + offset), h.probability * 2.0 / 3.0});
            hypotheses.push_back({std::max(0.0, h.delay + offset - spread), h.probability / 6.0});
            hypotheses.push_back({std::max(0.0, h.delay + offset + spread), h.probability / 6.0});
        }
        delay = std::make_shared<const DiscreteDelayDistribution>(std::move(hypotheses));
    };
    MeasurementTime& time = measurement.time;
    switch (measurement.kind()) {
    case MeasurementKind::kInclinometer:
    case MeasurementKind::kSpecificForce:
        shift(time.delay, 0);
        break;
    case MeasurementKind::kMotorEncoder:
        shift(time.track_delays[0], 1);
        shift(time.track_delays[1], 2);
        break;
    case MeasurementKind::kGyroscope:
    case MeasurementKind::kImuSpecificForce:
        break;
    }
}

Eigen::VectorXd EstimatorPipeline::timeOffsets() const
{
    if (!offset_estimator_) return backend_->timeOffsets();
    return Eigen::Vector3d(offset_estimator_->offset(0), offset_estimator_->offset(1), offset_estimator_->offset(2));
}

Eigen::VectorXd EstimatorPipeline::timeOffsetStd() const
{
    if (!offset_estimator_) return backend_->timeOffsetStd();
    return Eigen::Vector3d(offset_estimator_->std(0), offset_estimator_->std(1), offset_estimator_->std(2));
}

} // namespace crawler_estimator
