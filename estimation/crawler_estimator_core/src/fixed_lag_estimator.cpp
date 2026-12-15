// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/fixed_lag_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <variant>

#include <Eigen/Cholesky>

#include "crawler_estimator_core/gyro_model.hpp"
#include "crawler_estimator_core/inclinometer_model.hpp"
#include "crawler_estimator_core/math.hpp"

namespace crawler_estimator
{

namespace
{

constexpr int kN = static_cast<int>(kStateSize);
constexpr double kTimeTolerance = 1.0e-9;  // [s]

std::size_t index(MeasurementKind kind) { return static_cast<std::size_t>(kind); }

Eigen::MatrixXd scalar(double value) { return Eigen::MatrixXd::Constant(1, 1, value); }

} // namespace

FixedLagEstimator::FixedLagEstimator(const FixedLagConfig& config, const ProcessNoise& process_noise,
                                     const MotorKinematics& kinematics, const SpecificForceParameters& specific_force,
                                     double specific_force_gate, int specific_force_gate_patience,
                                     const SpecificForceParameters& imu_specific_force, const TurnSlide& turn_slide)
: config_(config), process_noise_(process_noise), turn_slide_(turn_slide), motor_model_(kinematics), specific_force_model_(specific_force),
  specific_force_gate_(specific_force_gate), specific_force_gate_patience_(specific_force_gate_patience),
  imu_specific_force_model_(imu_specific_force)
{
    if (!(config_.clone_period > 0.0) || config_.clones < 1) {
        throw std::invalid_argument("fixed_lag: clone_period must be > 0 and clones >= 1");
    }
    if (!(specific_force_gate_ >= 0.0) || specific_force_gate_patience_ < 1) {
        throw std::invalid_argument("specific_force_gate must be >= 0 and its patience >= 1");
    }
    for (std::size_t i = 0; i < kTimeOffsetCount; ++i) {
        if (!(config_.time_offsets.prior_std[i] >= 0.0) || !(config_.time_offsets.walk_std[i] >= 0.0)) {
            throw std::invalid_argument("time offsets: prior and walk std must be >= 0");
        }
    }
}

void FixedLagEstimator::reset(double stamp, const StateVector& mean, const StateCovariance& covariance)
{
    offsets_ = config_.time_offsets.enabled ? static_cast<Eigen::Index>(kTimeOffsetCount) : 0;
    mean_ = Eigen::VectorXd::Zero(kN + offsets_);
    mean_.head<kN>() = mean;
    covariance_ = Eigen::MatrixXd::Zero(kN + offsets_, kN + offsets_);
    covariance_.topLeftCorner<kN, kN>() = covariance;
    for (Eigen::Index i = 0; i < offsets_; ++i) {
        const double std = config_.time_offsets.prior_std[static_cast<std::size_t>(i)];
        covariance_(kN + i, kN + i) = std * std;
    }
    clone_stamps_.clear();
    state_.stamp = stamp;
    specific_force_rejections_ = 0;
    imu_specific_force_rejections_ = 0;
    probability_beyond_lag_ = 0.0;
    last_id_ = {};
    last_track_id_ = {};
    initialized_ = true;
    refreshState();
    addClone();
}

MeasurementResult FixedLagEstimator::process(const ManagedMeasurement& measurement)
{
    if (!initialized_) {
        throw std::logic_error("FixedLagEstimator must be reset before processing measurements");
    }
    if (measurement.stamp() + 1.0e-12 < state_.stamp) {
        return MeasurementResult::kTooOld;
    }
    predict(measurement.stamp());
    if (state_.stamp - clone_stamps_.back() >= config_.clone_period - kTimeTolerance) {
        addClone();
    }

    if (const auto* motor = std::get_if<MotorEncoderMeasurement>(&measurement.payload)) {
        return processMotor(measurement, *motor);
    }
    const int group = offsetGroup(measurement);
    const std::optional<std::vector<Hypothesis>> times =
        hypotheses(measurement.time.sample, measurement.time.sample_id, measurement.time.delay.get(),
                   last_id_[index(measurement.kind())], measurement.time.gateway_stamp, offset(group));
    if (!times) return MeasurementResult::kRepeated;

    return std::visit(
        [&](const auto& payload) {
            using T = std::decay_t<decltype(payload)>;
            if constexpr (std::is_same_v<T, GyroscopeMeasurement>) {
                return apply(*times, [&payload](const StateVector& x) {
                    Linearization linearization;
                    linearization.residual.setConstant(1, payload.angular_velocity_z -
                                                              GyroscopeModel::predictMeasurement(x));
                    linearization.H = GyroscopeModel::jacobian();
                    linearization.R = scalar(payload.variance);
                    return linearization;
                }, false);
            } else if constexpr (std::is_same_v<T, InclinometerMeasurement>) {
                // The inclinometer's filter (its accelerometer model).
                const double tau = specific_force_model_.parameters().filter_tau;
                return apply(*times, [&payload, tau](const StateVector& x) {
                    const InclinometerModel::MeasurementVector predicted =
                        InclinometerModel::predictMeasurement(x, tau);
                    const InclinometerModel::TangentBasis E = InclinometerModel::tangentBasis(predicted);
                    Linearization linearization;
                    linearization.residual = E * (InclinometerModel::measurementVector(payload) - predicted);
                    linearization.H = E * InclinometerModel::jacobian(x, tau);
                    linearization.R = InclinometerModel::measurementCovariance(payload);
                    return linearization;
                }, true, nullptr, group);
            } else if constexpr (std::is_base_of_v<SpecificForceMeasurement, T>) {
                const bool imu = std::is_same_v<T, ImuSpecificForceMeasurement>;
                const SpecificForceModel& sf = imu ? imu_specific_force_model_ : specific_force_model_;
                int* rejections = imu ? &imu_specific_force_rejections_ : &specific_force_rejections_;
                return apply(*times, [&payload, &sf](const StateVector& x) {
                    Linearization linearization;
                    linearization.residual = payload.specific_force - sf.predictMeasurement(x);
                    linearization.H = sf.jacobian(x);
                    linearization.R = sf.measurementCovariance(x, payload);
                    return linearization;
                }, true, rejections, group);
            } else {
                return MeasurementResult::kGated;
            }
        },
        measurement.payload);
}

void FixedLagEstimator::zeroYawRate(double variance)
{
    if (!initialized_) {
        throw std::logic_error("FixedLagEstimator must be reset before processing measurements");
    }
    if (!(variance > 0.0) || !std::isfinite(variance)) {
        throw std::invalid_argument("zero yaw rate variance must be positive");
    }
    apply({{state_.stamp, 1.0}}, [variance](const StateVector& x) {
        Linearization linearization;
        linearization.residual.setConstant(1, -x[kYawRate]);
        linearization.H = Eigen::MatrixXd::Zero(1, kN);
        linearization.H(0, kYawRate) = 1.0;
        linearization.R = scalar(variance);
        return linearization;
    }, false);
}

int FixedLagEstimator::offsetGroup(const ManagedMeasurement& measurement, std::size_t track) const
{
    if (offsets_ == 0) return -1;
    switch (measurement.kind()) {
    case MeasurementKind::kInclinometer:
    case MeasurementKind::kSpecificForce:
        return measurement.time.delay ? 0 : -1;
    case MeasurementKind::kMotorEncoder:
        return measurement.time.track_delays[track] ? 1 + static_cast<int>(track) : -1;
    case MeasurementKind::kGyroscope:
    case MeasurementKind::kImuSpecificForce:
        break;
    }
    return -1;  // the IMU is the reference
}

// With a delay PDF: one hypothesis per delay (shifted by the time offset); else the known sampling time;
// else the current time.
std::optional<std::vector<FixedLagEstimator::Hypothesis>> FixedLagEstimator::hypotheses(
    const std::optional<OracleSample>& sample, const std::optional<std::uint64_t>& online_id,
    const DiscreteDelayDistribution* delay, std::optional<std::uint64_t>& last_id, double gateway_stamp,
    double offset) const
{
    const std::optional<std::uint64_t> id = sample ? std::optional<std::uint64_t>(sample->id) : online_id;
    if (id) {
        if (last_id && *id <= *last_id) return std::nullopt;
        last_id = id;
    }
    std::vector<Hypothesis> times;
    if (delay) {
        for (const DelayHypothesis& hypothesis : delay->hypotheses()) {
            times.push_back({gateway_stamp - hypothesis.delay - offset, hypothesis.probability});
        }
    } else if (sample && std::isfinite(sample->stamp)) {
        times.push_back({std::min(sample->stamp, state_.stamp), 1.0});
    } else {
        times.push_back({state_.stamp, 1.0});
    }
    return times;
}

// Each track updates at its own sampling time. Without any timing both update the current state jointly.
// A track is new if its sample id (oracle, else online) is new; without ids, if it triggered the message.
MeasurementResult FixedLagEstimator::processMotor(const ManagedMeasurement& measurement,
                                                  const MotorEncoderMeasurement& motor)
{
    const auto& samples = measurement.time.track_samples;
    const auto& delays = measurement.time.track_delays;
    const auto& ids = measurement.time.track_sample_ids;
    const auto joint = [this, &motor](const StateVector& x) {
        Linearization linearization;
        linearization.residual = motor_model_.measurementVector(motor) - motor_model_.predictMeasurement(x);
        linearization.H = motor_model_.jacobian();
        linearization.R = motor_model_.measurementCovariance(motor, x);
        return linearization;
    };
    if (!samples[0] && !samples[1] && !delays[0] && !delays[1] && !ids[0] && !ids[1]) {
        apply({{state_.stamp, 1.0}}, joint, false);
        return MeasurementResult::kApplied;
    }

    std::array<std::optional<std::vector<Hypothesis>>, 2> times;
    for (std::size_t i = 0; i < 2; ++i) {
        if (!samples[i] && !delays[i] && !ids[i]) continue;
        if (!samples[i] && !ids[i] && measurement.motor_telemetry) {
            const MotorSideTelemetry& side = i == 0 ? measurement.motor_telemetry->left
                                                    : measurement.motor_telemetry->right;
            if (!side.encoder_fresh) continue;
        }
        times[i] = hypotheses(samples[i], ids[i], delays[i].get(), last_track_id_[i], measurement.time.gateway_stamp,
                              offset(offsetGroup(measurement, i)));
    }
    if (!times[0] && !times[1]) return MeasurementResult::kRepeated;

    // Both known and sampled together: one joint update.
    if (times[0] && times[1] && times[0]->size() == 1 && times[1]->size() == 1 && !delays[0] && !delays[1] &&
        std::abs(times[0]->front().stamp - times[1]->front().stamp) < kTimeTolerance) {
        return apply(*times[0], joint, false);
    }
    bool applied = false;
    for (std::size_t i = 0; i < 2; ++i) {
        if (!times[i]) continue;
        const TrackSide side = i == 0 ? TrackSide::kLeft : TrackSide::kRight;
        const MeasurementResult result = apply(*times[i], [this, &motor, side](const StateVector& x) {
            const TrackEncoderMeasurement track = motor_model_.trackMeasurement(motor, side, x);
            Linearization linearization;
            linearization.residual.setConstant(1, track.track_velocity - motor_model_.predictTrack(x, side));
            linearization.H = motor_model_.trackJacobian(side);
            linearization.R = scalar(track.variance);
            return linearization;
        }, false, nullptr, offsetGroup(measurement, i));
        applied = applied || result == MeasurementResult::kApplied;
    }
    return applied ? MeasurementResult::kApplied : MeasurementResult::kTooOld;
}

// Only the current block moves: P00 = F P00 F^T + Q, P0j = F P0j.
void FixedLagEstimator::predict(double stamp)
{
    const double dt = stamp - state_.stamp;
    if (dt <= 0.0) return;

    const StateVector previous = mean_.head<kN>();
    const StateCovariance F = ProcessModel::jacobian(previous, dt, turn_slide_);
    const StateCovariance Q = ProcessModel::processNoise(previous, dt, process_noise_, turn_slide_);
    mean_.head<kN>() = ProcessModel::propagate(previous, dt, turn_slide_);

    StateCovariance P00 = F * covariance_.topLeftCorner<kN, kN>() * F.transpose() + Q;
    covariance_.topLeftCorner<kN, kN>() = 0.5 * (P00 + P00.transpose());
    const Eigen::Index rest = covariance_.cols() - kN;
    if (rest > 0) {
        const Eigen::MatrixXd P0j = F * covariance_.topRightCorner(kN, rest);
        covariance_.topRightCorner(kN, rest) = P0j;
        covariance_.bottomLeftCorner(rest, kN) = P0j.transpose();
    }
    for (Eigen::Index i = 0; i < offsets_; ++i) {
        const double walk = config_.time_offsets.walk_std[static_cast<std::size_t>(i)];
        covariance_(statesEnd() + i, statesEnd() + i) += walk * walk * dt;
    }
    state_.stamp = stamp;
    refreshState();
}

// A copy of the current state after the last clone, before the time offsets.
void FixedLagEstimator::addClone()
{
    const Eigen::Index end = statesEnd();
    std::vector<Eigen::Index> order(static_cast<std::size_t>(mean_.size() + kN));
    for (Eigen::Index i = 0; i < mean_.size() + kN; ++i) {
        order[static_cast<std::size_t>(i)] = i < end ? i : i < end + kN ? i - end : i - kN;
    }
    mean_ = mean_(order).eval();
    covariance_ = covariance_(order, order).eval();
    clone_stamps_.push_back(state_.stamp);

    // Keep the lag: drop the oldest clone only when the next one already reaches back far enough.
    const double lag = config_.clones * config_.clone_period;
    while (clone_stamps_.size() > 1 && state_.stamp - clone_stamps_[1] >= lag - kTimeTolerance) dropOldestClone();
}

// Removes block 1 (the oldest clone).
void FixedLagEstimator::dropOldestClone()
{
    const Eigen::Index n = mean_.size();
    const Eigen::Index tail = n - 2 * kN;
    Eigen::VectorXd mean(n - kN);
    mean << mean_.head<kN>(), mean_.tail(tail);
    Eigen::MatrixXd covariance(n - kN, n - kN);
    covariance.topLeftCorner<kN, kN>() = covariance_.topLeftCorner<kN, kN>();
    covariance.topRightCorner(kN, tail) = covariance_.topRightCorner(kN, tail);
    covariance.bottomLeftCorner(tail, kN) = covariance_.bottomLeftCorner(tail, kN);
    covariance.bottomRightCorner(tail, tail) = covariance_.bottomRightCorner(tail, tail);
    mean_ = std::move(mean);
    covariance_ = std::move(covariance);
    clone_stamps_.erase(clone_stamps_.begin());
}

// Points in time: clones (blocks 1..n, oldest first), then the current state (block 0).
std::optional<FixedLagEstimator::Placement> FixedLagEstimator::place(double stamp) const
{
    Placement at;
    if (stamp >= state_.stamp - kTimeTolerance) {
        at.mean = mean_.head<kN>();
        at.rate = ProcessModel::derivative(at.mean, turn_slide_);
        return at;
    }
    if (clone_stamps_.empty() || stamp < clone_stamps_.front() - kTimeTolerance) return std::nullopt;

    // Last clone at or before the stamp.
    const auto after = std::upper_bound(clone_stamps_.begin(), clone_stamps_.end(), stamp + kTimeTolerance);
    const int i = static_cast<int>(after - clone_stamps_.begin()) - 1;
    const double t_a = clone_stamps_[static_cast<std::size_t>(i)];
    const bool last = after == clone_stamps_.end();
    const double t_b = last ? state_.stamp : *after;
    at.a = i + 1;
    at.b = last ? 0 : i + 2;
    at.w = t_b - t_a > kTimeTolerance ? std::clamp((stamp - t_a) / (t_b - t_a), 0.0, 1.0) : 0.0;

    const StateVector x_a = mean_.segment<kN>(kN * at.a);
    StateVector delta = mean_.segment<kN>(kN * at.b) - x_a;
    delta[kYawHull] = wrapAngle(delta[kYawHull]);
    at.mean = x_a + at.w * delta;
    at.rate = t_b - t_a > kTimeTolerance ? StateVector(delta / (t_b - t_a)) : ProcessModel::derivative(at.mean, turn_slide_);
    if (at.w == 0.0) at.b = at.a;
    return at;
}

// Hypotheses beyond the lag are dropped and the rest renormalized; equal placements are merged, or with
// collapse_span the hypotheses of each group in time order.
MeasurementResult FixedLagEstimator::apply(const std::vector<Hypothesis>& hypotheses, const MeasurementModel& model,
                                           bool wrap_yaw, int* gate_rejections, int offset_group)
{
    std::vector<Hypothesis> within;
    double total = 0.0;
    double beyond = 0.0;
    for (const Hypothesis& hypothesis : hypotheses) {
        if (!place(hypothesis.stamp)) {
            beyond += hypothesis.probability;
            continue;
        }
        within.push_back(hypothesis);
        total += hypothesis.probability;
    }
    probability_beyond_lag_ += beyond;
    if (within.empty()) return MeasurementResult::kTooOld;

    std::vector<WeightedPlacement> placements;
    if (config_.collapse_span > 0.0) {
        std::sort(within.begin(), within.end(), [](const Hypothesis& a, const Hypothesis& b) { return a.stamp < b.stamp; });
        for (std::size_t first = 0; first < within.size();) {
            std::size_t last = first;
            double probability = 0.0, mean = 0.0;
            while (last < within.size() && within[last].stamp - within[first].stamp <= config_.collapse_span) {
                probability += within[last].probability;
                mean += within[last].probability * within[last].stamp;
                ++last;
            }
            mean /= probability;
            double variance = 0.0;
            for (std::size_t i = first; i < last; ++i) {
                const double d = within[i].stamp - mean;
                variance += within[i].probability / probability * d * d;
            }
            if (const std::optional<Placement> at = place(mean)) placements.push_back({*at, probability / total, variance});
            first = last;
        }
    } else {
        for (const Hypothesis& hypothesis : within) {
            const Placement at = *place(hypothesis.stamp);
            const auto same = std::find_if(placements.begin(), placements.end(), [&at](const WeightedPlacement& p) {
                return p.at.a == at.a && p.at.b == at.b && std::abs(p.at.w - at.w) < 1.0e-12;
            });
            if (same != placements.end()) same->probability += hypothesis.probability / total;
            else placements.push_back({at, hypothesis.probability / total});
        }
    }
    return update(placements, model, wrap_yaw, gate_rejections, offset_group) ? MeasurementResult::kApplied
                                                                              : MeasurementResult::kGated;
}

// Per placement: x_i = x + K_i r_i, P_i = P - K_i (P H_i^T)^T, with H_i = [(1 - w) H at block a, w H at block b].
// Moment matched: x = sum p_i x_i, P = sum p_i (P_i + (x_i - x)(x_i - x)^T).
// The time offset t of the group shifts the sampling time: dh/dt = -H dx/dt (along the clones), a column of H_aug.
bool FixedLagEstimator::update(const std::vector<WeightedPlacement>& placements, const MeasurementModel& model,
                               bool wrap_yaw, int* gate_rejections, int offset_group)
{
    std::vector<Eigen::MatrixXd> gains, cross;
    std::vector<Eigen::VectorXd> corrections;
    double nis = 0.0;
    for (const WeightedPlacement& placement : placements) {
        const Placement& at = placement.at;
        const Linearization linearization = model(at.mean);
        const Eigen::MatrixXd& H = linearization.H;

        Eigen::MatrixXd PHt = covariance_.middleCols<kN>(kN * at.a) * H.transpose();
        Eigen::MatrixXd S = H * PHt.middleRows<kN>(kN * at.a);
        if (at.b != at.a) {
            const Eigen::MatrixXd PHt_b = covariance_.middleCols<kN>(kN * at.b) * H.transpose();
            const double v = 1.0 - at.w;
            S = v * v * S + v * at.w * (H * PHt.middleRows<kN>(kN * at.b) + H * PHt_b.middleRows<kN>(kN * at.a)) +
                at.w * at.w * (H * PHt_b.middleRows<kN>(kN * at.b));
            PHt = v * PHt + at.w * PHt_b;
        }
        if (offset_group >= 0) {
            const Eigen::Index t = statesEnd() + offset_group;
            const Eigen::VectorXd h = -H * at.rate;
            const Eigen::VectorXd c = PHt.row(t).transpose();
            S += c * h.transpose() + h * c.transpose() + covariance_(t, t) * h * h.transpose();
            PHt += covariance_.col(t) * h.transpose();
        }
        S += linearization.R;
        if (placement.time_variance > 0.0) {
            const Eigen::VectorXd h = H * at.rate;  // residual change with the sampling time (sign irrelevant)
            S += placement.time_variance * h * h.transpose();
        }

        Eigen::LDLT<Eigen::MatrixXd> solver(S);
        if (solver.info() != Eigen::Success || !solver.isPositive() || !linearization.residual.allFinite()) {
            throw std::runtime_error("Innovation covariance is non-positive definite or the residual is non-finite");
        }
        if (gate_rejections) {
            nis += placement.probability * linearization.residual.dot(solver.solve(linearization.residual));
        }
        gains.push_back(solver.solve(PHt.transpose()).transpose());
        corrections.push_back(gains.back() * linearization.residual);
        cross.push_back(std::move(PHt));
    }

    // Gate on the expected NIS.
    if (gate_rejections) {
        if (specific_force_gate_ > 0.0 && nis > specific_force_gate_) {
            if (*gate_rejections < specific_force_gate_patience_) {
                ++*gate_rejections;
                return false;
            }
        } else {
            *gate_rejections = 0;
        }
    }

    if (placements.size() == 1) {
        mean_ += corrections.front();
        covariance_ -= gains.front() * cross.front().transpose();
    } else {
        Eigen::VectorXd correction = Eigen::VectorXd::Zero(mean_.size());
        for (std::size_t i = 0; i < placements.size(); ++i) correction += placements[i].probability * corrections[i];
        for (std::size_t i = 0; i < placements.size(); ++i) {
            const double p = placements[i].probability;
            const Eigen::VectorXd spread = corrections[i] - correction;
            covariance_ -= p * gains[i] * cross[i].transpose();
            covariance_ += p * spread * spread.transpose();
        }
        mean_ += correction;
    }
    covariance_ = 0.5 * (covariance_ + covariance_.transpose()).eval();

    if (wrap_yaw) {
        for (Eigen::Index block = 0; block < statesEnd(); block += kN) {
            mean_[block + kYawHull] = wrapAngle(mean_[block + kYawHull]);
        }
    }
    normalizeHullSide();
    refreshState();
    return true;
}

// Keeps the inclination in [0, pi], for every block as the current state decides.
void FixedLagEstimator::normalizeHullSide()
{
    for (Eigen::Index block = 0; block < statesEnd(); block += kN) {
        mean_[block + kHullInclination] = wrapAngle(mean_[block + kHullInclination]);
    }
    if (mean_[kHullInclination] >= 0.0) return;

    for (Eigen::Index block = 0; block < statesEnd(); block += kN) {
        mean_[block + kXHull] = -mean_[block + kXHull];
        mean_[block + kYHull] = -mean_[block + kYHull];
        mean_[block + kYawHull] = wrapAngle(mean_[block + kYawHull] + kPi);
        mean_[block + kHullInclination] = -mean_[block + kHullInclination];
        for (const int index : {kXHull, kYHull, kHullInclination}) {
            covariance_.row(block + index) *= -1.0;
            covariance_.col(block + index) *= -1.0;
        }
    }
}

void FixedLagEstimator::refreshState()
{
    state_.mean = mean_.head<kN>();
    state_.covariance = covariance_.topLeftCorner<kN, kN>();
}

} // namespace crawler_estimator
