// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/context_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace crawler_estimator
{

namespace
{

double positiveValue(const YAML::Node& node, const char* key, double fallback)
{
    if (!node[key]) return fallback;
    const double value = node[key].as<double>();
    if (!std::isfinite(value) || value <= 0.0) throw std::runtime_error(std::string("context.") + key + " must be > 0");
    return value;
}

ContextLaw parseLaw(const YAML::Node& node, const char* key)
{
    const YAML::Node law = node[key];
    if (!law) return {};
    if (!law.IsSequence() || law.size() != 3) {
        throw std::runtime_error(std::string("context.") + key + " must be [C, a, b]: C (1 - rho)^a X^b");
    }
    ContextLaw result{law[0].as<double>(), law[1].as<double>(), law[2].as<double>()};
    if (!(result.scale >= 0.0) || !std::isfinite(result.ratio_exponent) || !std::isfinite(result.current_exponent)) {
        throw std::runtime_error(std::string("context.") + key + ": invalid law");
    }
    return result;
}

void parseRange(const YAML::Node& node, const char* key, double (&range)[2])
{
    if (!node[key]) return;
    const YAML::Node r = node[key];
    if (!r.IsSequence() || r.size() != 2 || !(r[0].as<double>() > 0.0) || !(r[1].as<double>() > r[0].as<double>())) {
        throw std::runtime_error(std::string("context.") + key + " must be [low, high], 0 < low < high");
    }
    range[0] = r[0].as<double>();
    range[1] = r[1].as<double>();
}

double law(const ContextLaw& l, double ratio, double current)
{
    return l.scale * std::pow(1.0 - ratio, l.ratio_exponent) * std::pow(current, l.current_exponent);
}

} // namespace

ContextConfig parseContextConfig(const YAML::Node& node)
{
    ContextConfig config;
    if (!node) return config;
    if (node["enabled"]) config.enabled = node["enabled"].as<bool>();
    if (node["apply"]) config.apply = node["apply"].as<bool>();
    config.geometric_track_separation =
        positiveValue(node, "geometric_track_separation", config.geometric_track_separation);
    config.force_per_current = positiveValue(node, "force_per_current", config.force_per_current);
    config.efficiency = positiveValue(node, "efficiency", config.efficiency);
    config.mass = positiveValue(node, "mass", config.mass);
    config.gravity = positiveValue(node, "gravity", config.gravity);
    config.min_track_difference = positiveValue(node, "min_track_difference", config.min_track_difference);
    config.max_mean_speed = positiveValue(node, "max_mean_speed", config.max_mean_speed);
    config.max_yaw_acceleration = positiveValue(node, "max_yaw_acceleration", config.max_yaw_acceleration);
    config.memory = positiveValue(node, "memory", config.memory);
    config.min_turning = positiveValue(node, "min_turning", config.min_turning);
    config.along = parseLaw(node, "along");
    config.across = parseLaw(node, "across");
    parseRange(node, "ratio_range", config.ratio_range);
    parseRange(node, "current_range", config.current_range);
    config.unready_noise_scale = positiveValue(node, "unready_noise_scale", config.unready_noise_scale);
    config.out_of_range_noise_scale = positiveValue(node, "out_of_range_noise_scale", config.out_of_range_noise_scale);
    if (config.ratio_range[1] >= 1.0) throw std::runtime_error("context.ratio_range must be below 1");
    return config;
}

ContextEstimator::ContextEstimator(const ContextConfig& config) : config_(config) {}

void ContextEstimator::observe(double stamp, double left_speed, double right_speed, double left_current,
                               double right_current, double yaw_rate, bool slipping)
{
    const double dt = last_stamp_ ? std::clamp(stamp - *last_stamp_, 0.0, 0.2) : 0.0;
    const double yaw_acceleration =
        last_yaw_rate_ && dt > 0.0 ? (yaw_rate - *last_yaw_rate_) / dt : std::numeric_limits<double>::infinity();
    last_stamp_ = stamp;
    last_yaw_rate_ = yaw_rate;

    const double difference = right_speed - left_speed;
    const bool turning = std::abs(difference) > config_.min_track_difference &&
                         0.5 * std::abs(left_speed + right_speed) < config_.max_mean_speed &&
                         std::abs(yaw_acceleration) < config_.max_yaw_acceleration && !slipping && dt > 0.0 &&
                         std::isfinite(left_current) && std::isfinite(right_current);
    if (!turning) return;

    // Forgotten per time of turning, so that standing or driving straight keeps the context.
    const double keep = std::exp(-dt / config_.memory);
    ratio_numerator_ = keep * ratio_numerator_ + dt * config_.geometric_track_separation * yaw_rate * difference;
    ratio_denominator_ = keep * ratio_denominator_ + dt * difference * difference;
    const double differential = 0.5 * (right_current - left_current) * (difference > 0.0 ? 1.0 : -1.0);
    const double current = differential * config_.force_per_current * config_.efficiency / (config_.mass * config_.gravity);
    current_sum_ = keep * current_sum_ + dt * current;
    weight_sum_ = keep * weight_sum_ + dt;
    turning_time_ = keep * turning_time_ + dt;
}

double ContextEstimator::turnRatio() const
{
    return ratio_denominator_ > 0.0 ? ratio_numerator_ / ratio_denominator_ : std::numeric_limits<double>::quiet_NaN();
}

double ContextEstimator::turningCurrent() const
{
    return weight_sum_ > 0.0 ? current_sum_ / weight_sum_ : std::numeric_limits<double>::quiet_NaN();
}

bool ContextEstimator::outOfRange() const
{
    if (!ready()) return false;
    const double ratio = turnRatio();
    const double current = turningCurrent();
    return !(ratio >= config_.ratio_range[0] && ratio <= config_.ratio_range[1] &&
             current >= config_.current_range[0] && current <= config_.current_range[1]);
}

TurnSlide ContextEstimator::turnSlide(const TurnSlide& configured) const
{
    if (!config_.enabled || !config_.apply) return configured;
    if (!ready()) {
        TurnSlide slide = configured;
        slide.noise_scale = config_.unready_noise_scale;
        return slide;
    }
    const double ratio = std::clamp(turnRatio(), config_.ratio_range[0], config_.ratio_range[1]);
    const double current = std::clamp(turningCurrent(), config_.current_range[0], config_.current_range[1]);
    TurnSlide slide = configured;
    slide.along = law(config_.along, ratio, current);
    slide.across = law(config_.across, ratio, current);
    slide.noise_scale = outOfRange() ? config_.out_of_range_noise_scale : 1.0;
    return slide;
}

} // namespace crawler_estimator
