// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/static_delay_model.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace crawler_estimator
{

namespace
{

std::shared_ptr<const DiscreteDelayDistribution> channel(const YAML::Node& pdfs, const std::string& name,
                                                         const StaticDelayModelConfig& config)
{
    const YAML::Node pdf = pdfs[name];
    if (!pdf || !pdf["delay"] || !pdf["probability"]) {
        throw std::runtime_error("delay PDF: channel " + name + " needs delay and probability lists");
    }
    const auto delays = pdf["delay"].as<std::vector<double>>();
    const auto probabilities = pdf["probability"].as<std::vector<double>>();
    if (delays.size() != probabilities.size()) {
        throw std::runtime_error("delay PDF: channel " + name + " has lists of different lengths");
    }
    std::vector<DelayHypothesis> hypotheses;
    for (std::size_t i = 0; i < delays.size(); ++i) hypotheses.push_back({delays[i], probabilities[i]});

    const DiscreteDelayDistribution distribution =
        DiscreteDelayDistribution(std::move(hypotheses)).transformed(config.shift, config.spread);
    if (config.mode == StaticDelayModelConfig::Mode::kMean) {
        return std::make_shared<const DiscreteDelayDistribution>(DiscreteDelayDistribution::delta(distribution.mean()));
    }
    return std::make_shared<const DiscreteDelayDistribution>(distribution.pruned(config.min_probability));
}

} // namespace

StaticDelayModelConfig parseStaticDelayModelConfig(const YAML::Node& node)
{
    StaticDelayModelConfig config;
    if (node["mode"]) {
        const std::string mode = node["mode"].as<std::string>();
        if (mode == "distribution") config.mode = StaticDelayModelConfig::Mode::kDistribution;
        else if (mode == "mean") config.mode = StaticDelayModelConfig::Mode::kMean;
        else throw std::runtime_error("delay_model.mode must be distribution or mean");
    }
    if (node["shift"]) config.shift = node["shift"].as<double>();
    if (node["spread"]) config.spread = node["spread"].as<double>();
    if (node["min_probability"]) config.min_probability = node["min_probability"].as<double>();
    if (node["sample_identity"]) {
        const std::string identity = node["sample_identity"].as<std::string>();
        if (identity == "online") config.sample_identity = true;
        else if (identity == "none") config.sample_identity = false;
        else throw std::runtime_error("delay_model.sample_identity must be online or none");
    }
    if (!std::isfinite(config.shift) || !(config.spread >= 0.0) || !(config.min_probability >= 0.0) ||
        config.min_probability >= 1.0) {
        throw std::runtime_error("delay_model: shift must be finite, spread >= 0 and min_probability in [0, 1)");
    }
    return config;
}

StaticDelayModel::StaticDelayModel(const YAML::Node& pdfs, const StaticDelayModelConfig& config)
{
    if (!pdfs || !pdfs.IsMap()) throw std::runtime_error("delay PDF: no channels map");
    kinds_[static_cast<std::size_t>(MeasurementKind::kGyroscope)] = channel(pdfs, "gyro", config);
    kinds_[static_cast<std::size_t>(MeasurementKind::kImuSpecificForce)] = channel(pdfs, "accel", config);
    kinds_[static_cast<std::size_t>(MeasurementKind::kInclinometer)] = channel(pdfs, "inclinometer", config);
    kinds_[static_cast<std::size_t>(MeasurementKind::kSpecificForce)] = channel(pdfs, "inclinometer_accel", config);
    tracks_[0] = channel(pdfs, "motor_encoder_l", config);
    tracks_[1] = channel(pdfs, "motor_encoder_r", config);
    if (config.sample_identity) identity_.emplace();
}

TimingPrediction StaticDelayModel::predict(const TimingMetadata& metadata)
{
    TimingPrediction prediction;
    prediction.delay = metadata.track ? track(*metadata.track) : distribution(metadata.kind);
    if (identity_) prediction.sample_id = identity_->id(metadata);
    count(prediction);
    return prediction;
}

std::shared_ptr<const DiscreteDelayDistribution> StaticDelayModel::distribution(MeasurementKind kind) const
{
    return kinds_[static_cast<std::size_t>(kind)];
}

std::shared_ptr<const DiscreteDelayDistribution> StaticDelayModel::track(TrackSide side) const
{
    return tracks_[side == TrackSide::kLeft ? 0 : 1];
}

} // namespace crawler_estimator
