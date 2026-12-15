// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/time_offset_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace crawler_estimator
{

namespace
{

constexpr int kMinSamples = 10;
constexpr double kMaxTrackGap = 0.5;     // [s] longer gaps between track samples are not compared
constexpr double kStandstill = 1.0e-3;   // [m/s] speed changes below this carry no timing

} // namespace

TimeOffsetEstimator::TimeOffsetEstimator(const TimeOffsetEstimatorConfig& config, const MotorKinematics& kinematics,
                                         double inclinometer_tau)
: config_(config), half_track_(0.5 * kinematics.track_separation), inclinometer_tau_(inclinometer_tau)
{
    if (!(config_.window > 0.0) || !(config_.range > 0.0) || !(config_.step > 0.0) || config_.step > config_.range ||
        !(config_.update_period > 0.0)) {
        throw std::invalid_argument("time offset estimation: window, range, step and update period must be > 0");
    }
    for (std::size_t i = 0; i < kOffsetGroupCount; ++i) {
        if (!(config_.prior_std[i] > 0.0)) throw std::invalid_argument("time offset estimation: prior std must be > 0");
        stds_[i] = config_.prior_std[i];
    }
}

void TimeOffsetEstimator::addImu(double time, const Eigen::Vector3d& specific_force, double forward_acceleration)
{
    if (!imu_.empty() && time <= imu_.back().time) return;
    double velocity = 0.0;
    if (!imu_.empty()) {
        const Imu& last = imu_.back();
        velocity = last.velocity + 0.5 * (last.acceleration + forward_acceleration) * (time - last.time);
    }
    imu_.push_back({time, specific_force, forward_acceleration, velocity});
}

void TimeOffsetEstimator::addGyro(double time, double yaw_rate)
{
    if (!gyro_.empty() && time <= gyro_.back().first) return;
    gyro_.emplace_back(time, yaw_rate);
}

void TimeOffsetEstimator::addInclinometer(double time, const Eigen::Vector3d& specific_force)
{
    inclinometer_.emplace_back(time, specific_force);
}

void TimeOffsetEstimator::addTrack(TrackSide side, double time, double speed, bool slipping)
{
    tracks_[side == TrackSide::kLeft ? 0 : 1].push_back({time, speed, slipping});
}

void TimeOffsetEstimator::update(double now)
{
    if (now - last_update_ < config_.update_period) return;
    last_update_ = now;
    prune(now);
    int samples = 0;
    const std::vector<double> inclinometer = inclinometerCost(samples);
    estimate(0, inclinometer, samples);
    for (std::size_t side = 0; side < 2; ++side) {
        const std::vector<double> track = trackCost(side, samples);
        estimate(1 + side, track, samples);
    }
}

bool TimeOffsetEstimator::imuAt(double time, Imu& value) const
{
    if (imu_.size() < 2 || time < imu_.front().time || time > imu_.back().time) return false;
    const auto after = std::upper_bound(imu_.begin(), imu_.end(), time,
                                        [](double t, const Imu& sample) { return t < sample.time; });
    if (after == imu_.end()) {
        value = imu_.back();
        return true;
    }
    const Imu& a = *(after - 1);
    const Imu& b = *after;
    const double w = (time - a.time) / (b.time - a.time);
    value = {time, a.force + w * (b.force - a.force), a.acceleration + w * (b.acceleration - a.acceleration),
             a.velocity + w * (b.velocity - a.velocity)};
    return true;
}

bool TimeOffsetEstimator::yawRateAt(double time, double& rate) const
{
    if (gyro_.size() < 2 || time < gyro_.front().first || time > gyro_.back().first) return false;
    const auto after = std::upper_bound(gyro_.begin(), gyro_.end(), time,
                                        [](double t, const std::pair<double, double>& s) { return t < s.first; });
    if (after == gyro_.end()) {
        rate = gyro_.back().second;
        return true;
    }
    const auto& [ta, ra] = *(after - 1);
    const auto& [tb, rb] = *after;
    rate = ra + (time - ta) / (tb - ta) * (rb - ra);
    return true;
}

std::vector<double> TimeOffsetEstimator::inclinometerCost(int& samples) const
{
    const int grid = static_cast<int>(std::lround(2.0 * config_.range / config_.step)) + 1;
    // Per sample and offset: in-plane difference.
    std::vector<std::vector<Eigen::Vector2d>> differences;
    for (const auto& [time, force] : inclinometer_) {
        std::vector<Eigen::Vector2d> row;
        Imu imu;
        for (int j = 0; j < grid; ++j) {
            const double offset = -config_.range + j * config_.step;
            if (!imuAt(time - offset - inclinometer_tau_, imu)) break;
            row.push_back((force - imu.force).head<2>());
        }
        if (static_cast<int>(row.size()) == grid) differences.push_back(std::move(row));
    }
    samples = static_cast<int>(differences.size());
    if (samples < kMinSamples) return {};
    std::vector<double> cost(static_cast<std::size_t>(grid), 0.0);
    for (int j = 0; j < grid; ++j) {
        Eigen::Vector2d mean = Eigen::Vector2d::Zero();
        for (const auto& row : differences) mean += row[static_cast<std::size_t>(j)];
        mean /= samples;
        for (const auto& row : differences) cost[static_cast<std::size_t>(j)] += (row[static_cast<std::size_t>(j)] - mean).squaredNorm();
    }
    return cost;
}

std::vector<double> TimeOffsetEstimator::trackCost(std::size_t side, int& samples) const
{
    const int grid = static_cast<int>(std::lround(2.0 * config_.range / config_.step)) + 1;
    const double sign = side == 0 ? -1.0 : 1.0;  // track speed = v -+ b/2 r
    // Per pair and offset: measured minus predicted speed change; and the pair's duration.
    std::vector<std::vector<double>> errors;
    std::vector<double> durations;
    const auto& track = tracks_[side];
    for (std::size_t i = 1; i < track.size(); ++i) {
        const Track& a = track[i - 1];
        const Track& b = track[i];
        if (a.slipping || b.slipping || b.time - a.time > kMaxTrackGap || b.time <= a.time) continue;
        std::vector<double> row;
        Imu ia, ib;
        double ra = 0.0, rb = 0.0;
        for (int j = 0; j < grid; ++j) {
            const double offset = -config_.range + j * config_.step;
            if (!imuAt(a.time - offset, ia) || !imuAt(b.time - offset, ib) || !yawRateAt(a.time - offset, ra) ||
                !yawRateAt(b.time - offset, rb)) {
                break;
            }
            row.push_back((b.speed - a.speed) - (ib.velocity - ia.velocity + sign * half_track_ * (rb - ra)));
        }
        if (static_cast<int>(row.size()) != grid) continue;
        // Standstill: no timing in it.
        const double predicted = row[static_cast<std::size_t>(grid / 2)] - (b.speed - a.speed);
        if (std::abs(b.speed - a.speed) < kStandstill && std::abs(predicted) < kStandstill) continue;
        errors.push_back(std::move(row));
        durations.push_back(b.time - a.time);
    }
    samples = static_cast<int>(errors.size());
    if (samples < kMinSamples) return {};
    double duration_squares = 0.0;
    for (const double d : durations) duration_squares += d * d;
    std::vector<double> cost(static_cast<std::size_t>(grid), 0.0);
    for (int j = 0; j < grid; ++j) {
        // Least-squares acceleration bias: error = bias * duration.
        double cross = 0.0;
        for (std::size_t k = 0; k < errors.size(); ++k) cross += errors[k][static_cast<std::size_t>(j)] * durations[k];
        const double bias = cross / duration_squares;
        for (std::size_t k = 0; k < errors.size(); ++k) {
            const double residual = errors[k][static_cast<std::size_t>(j)] - bias * durations[k];
            cost[static_cast<std::size_t>(j)] += residual * residual;
        }
    }
    return cost;
}

void TimeOffsetEstimator::estimate(std::size_t group, const std::vector<double>& cost, int samples)
{
    samples_[group] = samples;
    if (cost.empty()) return;  // keep the last estimate
    const double prior = config_.prior_std[group];
    std::vector<double> log_posterior(cost.size());
    for (std::size_t j = 0; j < cost.size(); ++j) {
        const double offset = -config_.range + static_cast<double>(j) * config_.step;
        log_posterior[j] = -0.5 * samples * std::log(std::max(cost[j], 1e-300)) - 0.5 * offset * offset / (prior * prior);
    }
    const double peak = *std::max_element(log_posterior.begin(), log_posterior.end());
    double total = 0.0, mean = 0.0, square = 0.0;
    for (std::size_t j = 0; j < cost.size(); ++j) {
        const double offset = -config_.range + static_cast<double>(j) * config_.step;
        const double p = std::exp(log_posterior[j] - peak);
        total += p;
        mean += p * offset;
        square += p * offset * offset;
    }
    mean /= total;
    offsets_[group] = mean;
    stds_[group] = std::sqrt(std::max(square / total - mean * mean, config_.step * config_.step / 12.0));
}

void TimeOffsetEstimator::prune(double now)
{
    const double oldest = now - config_.window;
    const double keep = oldest - config_.range - inclinometer_tau_ - 1.0;  // IMU history for shifted lookups
    while (!imu_.empty() && imu_.front().time < keep) imu_.pop_front();
    while (!gyro_.empty() && gyro_.front().first < keep) gyro_.pop_front();
    while (!inclinometer_.empty() && inclinometer_.front().first < oldest) inclinometer_.pop_front();
    for (auto& track : tracks_) {
        while (!track.empty() && track.front().time < oldest) track.pop_front();
    }
}

} // namespace crawler_estimator
