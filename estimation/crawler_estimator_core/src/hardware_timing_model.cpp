// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/hardware_timing_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace crawler_estimator
{

namespace
{

using Grid = HardwareTimingModel::Grid;

constexpr double kStep = 1.0e-4;  // [s] fine grid of the convolutions
const char* const kChannels[kTimingChannelCount] = {"gyro", "accel", "inclinometer", "inclinometer_accel",
                                                    "motor_encoder_l", "motor_encoder_r"};

std::size_t channelOf(const TimingMetadata& metadata)
{
    if (metadata.track) return *metadata.track == TrackSide::kLeft ? 4 : 5;
    switch (metadata.kind) {
    case MeasurementKind::kGyroscope: return 0;
    case MeasurementKind::kImuSpecificForce: return 1;
    case MeasurementKind::kInclinometer: return 2;
    case MeasurementKind::kSpecificForce: return 3;
    case MeasurementKind::kMotorEncoder: break;
    }
    throw std::logic_error("motor encoder timing needs a track");
}

Grid point(double value)
{
    return {static_cast<int>(std::lround(value / kStep)), {1.0}};
}

// Uniform in [a, b]: each bin gets its overlap.
Grid uniform(double a, double b)
{
    if (b - a < kStep) return point(0.5 * (a + b));
    const int first = static_cast<int>(std::floor(a / kStep + 0.5));
    const int last = static_cast<int>(std::ceil(b / kStep - 0.5));
    Grid grid{first, std::vector<double>(static_cast<std::size_t>(last - first + 1), 0.0)};
    for (int i = first; i <= last; ++i) {
        const double overlap = std::min(b, (i + 0.5) * kStep) - std::max(a, (i - 0.5) * kStep);
        grid.p[static_cast<std::size_t>(i - first)] = std::max(0.0, overlap) / (b - a);
    }
    return grid;
}

// Gamma with this mean and std, integrated over the bins (10 points each).
Grid gamma(double mean, double std)
{
    if (std < kStep) return point(mean);
    const double shape = (mean / std) * (mean / std);
    const double scale = std * std / mean;
    const int bins = static_cast<int>(std::ceil((mean + 10.0 * std) / kStep)) + 1;
    Grid grid{0, std::vector<double>(static_cast<std::size_t>(bins), 0.0)};
    double total = 0.0;
    for (int i = 0; i < bins; ++i) {
        for (int j = 0; j < 10; ++j) {
            const double t = (i - 0.5 + (j + 0.5) / 10.0) * kStep;
            if (t <= 0.0) continue;
            const double density =
                std::exp((shape - 1.0) * std::log(t) - t / scale - std::lgamma(shape) - shape * std::log(scale));
            grid.p[static_cast<std::size_t>(i)] += density;
            total += density;
        }
    }
    for (double& p : grid.p) p /= total;
    return grid;
}

// Normal with zero mean, over +-4 std.
Grid normal(double std)
{
    if (std < kStep) return point(0.0);
    const int half = static_cast<int>(std::ceil(4.0 * std / kStep));
    Grid grid{-half, std::vector<double>(static_cast<std::size_t>(2 * half + 1), 0.0)};
    const double scale = 1.0 / (std * std::sqrt(2.0));
    double total = 0.0;
    for (int i = -half; i <= half; ++i) {
        const double p = 0.5 * (std::erf((i + 0.5) * kStep * scale) - std::erf((i - 0.5) * kStep * scale));
        grid.p[static_cast<std::size_t>(i + half)] = p;
        total += p;
    }
    for (double& p : grid.p) p /= total;
    return grid;
}

Grid discretize(const DelayComponent& component)
{
    Grid grid = component.type == DelayComponent::Type::kConstant ? point(component.a)
                : component.type == DelayComponent::Type::kUniform ? uniform(component.a, component.b)
                                                                    : gamma(component.a, component.b);
    grid.offset += static_cast<int>(std::lround(component.shift / kStep));
    if (component.idle <= 0.0) return grid;
    for (double& p : grid.p) p *= 1.0 - component.idle;
    // Add the idle mass at 0.
    const int first = std::min(grid.offset, 0);
    Grid mixed{first, std::vector<double>(grid.p.size() + static_cast<std::size_t>(grid.offset - first), 0.0)};
    for (std::size_t i = 0; i < grid.p.size(); ++i) mixed.p[i + static_cast<std::size_t>(grid.offset - first)] = grid.p[i];
    if (mixed.p.size() < static_cast<std::size_t>(1 - first)) mixed.p.resize(static_cast<std::size_t>(1 - first), 0.0);
    const int shift = static_cast<int>(std::lround(component.shift / kStep));
    mixed.p[static_cast<std::size_t>(shift - first)] += component.idle;
    return mixed;
}

Grid convolve(const Grid& a, const Grid& b)
{
    Grid sum{a.offset + b.offset, std::vector<double>(a.p.size() + b.p.size() - 1, 0.0)};
    for (std::size_t i = 0; i < a.p.size(); ++i) {
        if (a.p[i] == 0.0) continue;
        for (std::size_t j = 0; j < b.p.size(); ++j) sum.p[i + j] += a.p[i] * b.p[j];
    }
    return sum;
}

Grid convolveAll(const std::vector<DelayComponent>& components)
{
    Grid sum = point(0.0);
    for (const DelayComponent& component : components) sum = convolve(sum, discretize(component));
    return sum;
}

double median(const Grid& grid)
{
    double cumulative = 0.0;
    for (std::size_t i = 0; i < grid.p.size(); ++i) {
        cumulative += grid.p[i];
        if (cumulative >= 0.5) return (grid.offset + static_cast<double>(i)) * kStep;
    }
    return (grid.offset + static_cast<double>(grid.p.size()) - 1.0) * kStep;
}

// Delays shifted by `shift`, on the output resolution, negative ones at 0. Neighbouring bins below
// min_probability are merged at their mean (thin tails keep their mass).
DiscreteDelayDistribution toDistribution(const Grid& grid, double shift, double resolution, double min_probability)
{
    std::vector<DelayHypothesis> bins;
    for (std::size_t i = 0; i < grid.p.size(); ++i) {
        if (grid.p[i] <= 0.0) continue;
        const double delay = shift + (grid.offset + static_cast<double>(i)) * kStep;
        const double binned = std::max(0.0, std::round(delay / resolution) * resolution);
        if (!bins.empty() && bins.back().delay == binned) bins.back().probability += grid.p[i];
        else bins.push_back({binned, grid.p[i]});
    }
    std::vector<DelayHypothesis> hypotheses;
    DelayHypothesis small{0.0, 0.0};
    const auto flush = [&]() {
        if (small.probability > 0.0) hypotheses.push_back({small.delay / small.probability, small.probability});
        small = {0.0, 0.0};
    };
    for (const DelayHypothesis& bin : bins) {
        if (bin.probability >= min_probability) {
            flush();
            hypotheses.push_back(bin);
            continue;
        }
        small.delay += bin.probability * bin.delay;
        small.probability += bin.probability;
        if (small.probability >= min_probability) flush();
    }
    flush();
    return DiscreteDelayDistribution(std::move(hypotheses)).pruned(min_probability);
}

DelayComponent parseComponent(const YAML::Node& node, const std::string& key)
{
    DelayComponent component;
    if (node["constant"]) {
        component.a = node["constant"].as<double>();
    } else if (node["uniform"]) {
        component.type = DelayComponent::Type::kUniform;
        component.a = node["uniform"][0].as<double>();
        component.b = node["uniform"][1].as<double>();
    } else if (node["gamma"]) {
        component.type = DelayComponent::Type::kGamma;
        component.a = node["gamma"][0].as<double>();
        component.b = node["gamma"][1].as<double>();
    } else {
        throw std::runtime_error("hardware timing " + key + ": needs constant, uniform or gamma");
    }
    if (node["idle"]) component.idle = node["idle"].as<double>();
    if (node["shift"]) component.shift = node["shift"].as<double>();
    const bool valid = std::isfinite(component.a) && std::isfinite(component.b) && component.a >= 0.0 &&
                       (component.type != DelayComponent::Type::kUniform || component.b >= component.a) &&
                       (component.type != DelayComponent::Type::kGamma || (component.a > 0.0 && component.b >= 0.0)) &&
                       component.idle >= 0.0 && component.idle < 1.0 && std::isfinite(component.shift);
    if (!valid) throw std::runtime_error("hardware timing " + key + ": invalid values");
    return component;
}

} // namespace

const char* timingChannelName(std::size_t channel)
{
    return kChannels[channel];
}

HardwareTimingConfig parseHardwareTimingConfig(const YAML::Node& timing, const YAML::Node& options)
{
    HardwareTimingConfig config;
    if (timing["stamp_resolution"]) config.stamp_resolution = timing["stamp_resolution"].as<double>();
    if (options["resolution"]) config.resolution = options["resolution"].as<double>();
    if (options["min_probability"]) config.min_probability = options["min_probability"].as<double>();
    if (options["lattice"]) config.lattice = options["lattice"].as<bool>();
    if (options["lattice_window"]) config.lattice_window = options["lattice_window"].as<int>();
    if (options["encoder_clock"]) config.encoder_clock = options["encoder_clock"].as<bool>();
    if (options["export_features"]) config.export_features = options["export_features"].as<bool>();
    if (options["offset_std"]) {
        const std::string scope = options["offset_std"].as<std::string>();
        if (scope != "all" && scope != "imu") throw std::runtime_error("delay_model.offset_std must be all or imu");
        config.imu_offset_only = scope == "imu";
    }
    if (!(config.stamp_resolution >= 0.0) || !(config.resolution > 0.0) || !(config.min_probability >= 0.0) ||
        config.min_probability >= 1.0 || config.lattice_window < 10) {
        throw std::runtime_error("hardware timing: stamp_resolution >= 0, resolution > 0, "
                                 "min_probability in [0, 1) and lattice_window >= 10");
    }
    const YAML::Node channels = timing["channels"];
    for (std::size_t i = 0; i < kTimingChannelCount; ++i) {
        const YAML::Node channel = channels ? channels[kChannels[i]] : YAML::Node();
        if (!channel) throw std::runtime_error(std::string("hardware timing: no channel ") + kChannels[i]);
        ChannelTiming& timing_i = config.channels[i];
        if (channel["period"]) timing_i.period = channel["period"].as<double>();
        if (channel["offset_std"]) timing_i.offset_std = channel["offset_std"].as<double>();
        if (channel["offset_walk"]) timing_i.offset_walk = channel["offset_walk"].as<double>();
        if (channel["counts_per_rev"]) timing_i.counts_per_rev = channel["counts_per_rev"].as<double>();
        if (channel["velocity_window"]) timing_i.velocity_window = channel["velocity_window"].as<double>();
        if (!(timing_i.counts_per_rev >= 0.0) || !(timing_i.velocity_window >= 0.0)) {
            throw std::runtime_error("hardware timing: counts_per_rev and velocity_window must be >= 0");
        }
        if (!(timing_i.period >= 0.0) || !(timing_i.offset_std >= 0.0) || !(timing_i.offset_walk >= 0.0)) {
            throw std::runtime_error("hardware timing: period, offset_std and offset_walk must be >= 0");
        }
        const std::string name = kChannels[i];
        if (channel["sample_age"]) timing_i.age.push_back(parseComponent(channel["sample_age"], name + ".sample_age"));
        for (const char* key : {"device", "bus_wait", "frame", "gateway"}) {
            if (channel[key]) timing_i.transport.push_back(parseComponent(channel[key], name + "." + key));
        }
    }
    return config;
}

HardwareTimingModel::HardwareTimingModel(const HardwareTimingConfig& config) : config_(config)
{
    for (std::size_t i = 0; i < kTimingChannelCount; ++i) {
        const ChannelTiming& channel = config_.channels[i];
        Grid transport = convolveAll(channel.transport);
        if (config_.stamp_resolution > 0.0) {
            // Floored stamps: -stamp_resolution..0.
            transport = convolve(transport, uniform(-config_.stamp_resolution, 0.0));
        }
        const Grid age = convolveAll(channel.age);
        priors_[i] = std::make_shared<const DiscreteDelayDistribution>(
            toDistribution(convolve(age, transport), 0.0, config_.resolution, config_.min_probability));
        const double phase = 0.5 * std::max(config_.stamp_resolution, kStep);
        const bool imu = i < 2;
        const double offset_std = config_.imu_offset_only && !imu ? 0.0 : channel.offset_std;
        locked_offset_[i] = convolve(convolve(convolve(age, point(median(transport))), uniform(-phase, phase)),
                                     normal(offset_std));
        lattices_[i].period = channel.period;
        prior_medians_[i] = priors_[i]->quantile(0.5);
    }
    if (config_.export_features) features_.emplace();
}

TimingPrediction HardwareTimingModel::predict(const TimingMetadata& metadata)
{
    const std::size_t channel = channelOf(metadata);
    details_ = TimingPredictionDetails{};
    details_.channel = channel;
    details_.prior_median = prior_medians_[channel];
    details_.prior_std = priors_[channel]->standardDeviation();
    details_.period = config_.channels[channel].period;
    TimingPrediction prediction = predictTiming(metadata);
    details_.mode = on_encoder_clock_ ? 2 : locked_ ? 1 : 0;
    if (features_) prediction.features = features_->compute(metadata, prediction, details_);
    count(prediction, locked_ && !on_encoder_clock_, on_encoder_clock_);
    return prediction;
}

TimingPrediction HardwareTimingModel::predictTiming(const TimingMetadata& metadata)
{
    const std::size_t channel = channelOf(metadata);
    TimingPrediction prediction{priors_[channel], identity_.id(metadata), {}};
    locked_ = false;
    on_encoder_clock_ = false;
    if (!metadata.new_content || metadata.duplicate || metadata.out_of_order) return prediction;
    // Without a lattice lock: the encoder clock.
    std::optional<double> encoder_excess;
    if (metadata.track && config_.encoder_clock) encoder_excess = encoderClock(channel, metadata);
    const auto fallback = [&]() {
        if (encoder_excess) {
            locked_ = on_encoder_clock_ = true;
            details_.excess = *encoder_excess;
            prediction.delay = latticeDelay(channel, *encoder_excess);
        }
        return prediction;
    };
    Lattice& lattice = lattices_[channel];
    if (!config_.lattice || lattice.period <= 0.0) return fallback();

    // A time jump (stamps back, or a long gap) starts the lattice anew.
    constexpr double kMaxGap = 10.0;  // [s]
    const double stamp = metadata.gateway_stamp;
    if (!lattice.samples.empty() &&
        (stamp < lattice.samples.back().second - 1e-3 || stamp - lattice.samples.back().second > kMaxGap)) {
        lattice.samples.clear();
    }
    // Sample index from the gap to the previous one.
    std::int64_t index = 0;
    if (!lattice.samples.empty()) {
        const auto& [last_index, last_stamp] = lattice.samples.back();
        index = last_index + std::max<std::int64_t>(1, std::llround((stamp - last_stamp) / lattice.period));
    }
    lattice.samples.emplace_back(index, stamp);
    if (static_cast<int>(lattice.samples.size()) > config_.lattice_window) lattice.samples.pop_front();
    if (static_cast<int>(lattice.samples.size()) < config_.lattice_window) return fallback();

    // Period by least squares, phase by the median.
    const double n = static_cast<double>(lattice.samples.size());
    double sk = 0.0, ss = 0.0, skk = 0.0, sks = 0.0;
    for (const auto& [k, s] : lattice.samples) {
        const double kd = static_cast<double>(k - lattice.samples.front().first);
        sk += kd; ss += s; skk += kd * kd; sks += kd * s;
    }
    const double period = (n * sks - sk * ss) / (n * skk - sk * sk);
    std::vector<double> offsets;
    for (const auto& [k, s] : lattice.samples) {
        offsets.push_back(s - period * static_cast<double>(k - lattice.samples.front().first));
    }
    const double last_offset = offsets.back();
    const auto at = [&offsets](double q) {
        const auto it = offsets.begin() + static_cast<std::ptrdiff_t>(q * static_cast<double>(offsets.size() - 1));
        std::nth_element(offsets.begin(), it, offsets.end());
        return *it;
    };
    const double phase = at(0.5);
    const double x = last_offset - phase;
    details_.lattice_excess = x;
    details_.lattice_spread = at(0.95) - at(0.05);
    details_.lattice_samples = static_cast<int>(lattice.samples.size());
    // Locked while the offsets spread less than half a period: the indices are unambiguous.
    if (!(period > 0.5 * lattice.period && period < 1.5 * lattice.period) || at(0.95) - at(0.05) >= 0.5 * period ||
        std::abs(x) >= 0.5 * period) {
        return fallback();
    }
    locked_ = true;
    details_.excess = x;
    prediction.delay = latticeDelay(channel, x);
    return prediction;
}

std::optional<double> HardwareTimingModel::encoderClock(std::size_t channel, const TimingMetadata& metadata)
{
    constexpr double kMinSpeed = 1.0;     // [rev/s] slower: counts give no interval
    constexpr double kMaxInterval = 0.5;  // [s]
    constexpr double kMaxMismatch = 0.1;  // [s] interval against the stamp interval
    constexpr double kMaxFraction = 0.3;  // of a period: count interval against whole periods
    constexpr int kMinChain = 10;         // samples
    const ChannelTiming& timing = config_.channels[channel];
    EncoderClock& clock = encoder_clocks_[channel - 4];
    if (timing.counts_per_rev <= 0.0 || timing.period <= 0.0 || !metadata.encoder_position) return std::nullopt;

    bool linked = false;
    if (clock.position) {
        // Counts moved = mean speed over the interval; the speeds are half a window late.
        const double revolutions = static_cast<double>(*metadata.encoder_position - *clock.position) /
                                   timing.counts_per_rev;
        const double before = clock.rpm / 60.0;
        const double after = metadata.encoder_rpm / 60.0;
        const double mean = 0.5 * (before + after);
        if (std::abs(before) >= kMinSpeed && std::abs(after) >= kMinSpeed && before * after > 0.0) {
            const double interval = (revolutions - (after - before) * 0.5 * timing.velocity_window) / mean;
            const double periods = std::max(1.0, std::round(interval / timing.period));
            if (interval > 0.0 && interval < kMaxInterval &&
                std::abs(interval - (metadata.gateway_stamp - clock.stamp)) < kMaxMismatch &&
                std::abs(interval - periods * timing.period) < kMaxFraction * timing.period) {
                clock.time += periods * timing.period;
                linked = true;
            }
        }
    }
    if (!linked) {
        clock.samples.clear();
        clock.time = metadata.gateway_stamp;
    }
    clock.position = metadata.encoder_position;
    clock.rpm = metadata.encoder_rpm;
    clock.stamp = metadata.gateway_stamp;
    clock.samples.emplace_back(clock.time, metadata.gateway_stamp);
    if (static_cast<int>(clock.samples.size()) > config_.lattice_window) clock.samples.pop_front();
    details_.chain_samples = static_cast<int>(clock.samples.size());
    if (static_cast<int>(clock.samples.size()) < kMinChain) return std::nullopt;

    // Phase: the median stamp over the chain time.
    std::vector<double> offsets;
    for (const auto& [time, stamp] : clock.samples) offsets.push_back(stamp - time);
    const double last = offsets.back();
    const auto middle = offsets.begin() + static_cast<std::ptrdiff_t>(offsets.size() / 2);
    std::nth_element(offsets.begin(), middle, offsets.end());
    return last - *middle;
}

std::shared_ptr<const DiscreteDelayDistribution> HardwareTimingModel::latticeDelay(std::size_t channel,
                                                                                   double excess) const
{
    return std::make_shared<const DiscreteDelayDistribution>(
        toDistribution(locked_offset_[channel], excess, config_.resolution, config_.min_probability));
}

} // namespace crawler_estimator
