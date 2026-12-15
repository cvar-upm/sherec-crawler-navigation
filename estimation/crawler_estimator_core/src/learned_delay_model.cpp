// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/learned_delay_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "crawler_estimator_core/timing_features.hpp"

namespace crawler_estimator
{

namespace
{

std::size_t featureIndex(const std::string& name)
{
    const auto& names = TimingFeatures::names();
    const auto it = std::find(names.begin(), names.end(), name.rfind("f_", 0) == 0 ? name.substr(2) : name);
    if (it == names.end()) throw std::runtime_error("learned delay model: unknown feature " + name);
    return static_cast<std::size_t>(it - names.begin());
}

ResidualNetwork parseNetwork(const YAML::Node& group, const std::string& name)
{
    const std::string where = "learned delay model, group " + name + ": ";
    ResidualNetwork network;
    const YAML::Node inputs = group["inputs"];
    const YAML::Node bins = group["bins"];
    if (!inputs || !bins || !(group["members"] || group["layers"])) {
        throw std::runtime_error(where + "needs inputs, bins and members (or layers)");
    }
    const auto features = inputs["features"].as<std::vector<std::string>>();
    for (const std::string& feature : features) network.index.push_back(featureIndex(feature));
    network.median = inputs["median"].as<std::vector<double>>();
    network.scale = inputs["scale"].as<std::vector<double>>();
    if (network.median.size() != features.size() || network.scale.size() != features.size()) {
        throw std::runtime_error(where + "one median and scale per feature");
    }
    for (const double scale : network.scale) {
        if (!(scale > 0.0)) throw std::runtime_error(where + "scales must be > 0");
    }
    for (const auto& missing : inputs["missing"].as<std::vector<std::string>>(std::vector<std::string>{})) {
        const auto it = std::find(features.begin(), features.end(), missing);
        if (it == features.end()) throw std::runtime_error(where + "missing " + missing + " is no feature");
        network.missing.push_back(static_cast<std::size_t>(it - features.begin()));
    }
    if (group["hardware_weight"]) network.hardware_weight = group["hardware_weight"].as<double>();
    if (!(network.hardware_weight >= 0.0 && network.hardware_weight < 1.0)) {
        throw std::runtime_error(where + "hardware_weight must be in [0, 1)");
    }
    network.first = bins["first"].as<double>();
    network.width = bins["width"].as<double>();
    const auto count = bins["count"].as<std::size_t>();
    if (!std::isfinite(network.first) || !(network.width > 0.0) || count < 2) {
        throw std::runtime_error(where + "bins need a finite first, width > 0 and count >= 2");
    }

    std::vector<YAML::Node> members;
    if (group["members"]) {
        for (const YAML::Node& member : group["members"]) members.push_back(member);
    } else {
        members.push_back(group["layers"]);
    }
    for (const YAML::Node& member : members) {
        std::size_t width = network.index.size() + network.missing.size();
        std::vector<ResidualNetwork::Layer> layers;
        for (const YAML::Node& node : member) {
            ResidualNetwork::Layer layer;
            layer.inputs = width;
            for (const YAML::Node& row : node["weights"]) {
                const auto values = row.as<std::vector<double>>();
                if (values.size() != width) throw std::runtime_error(where + "layer weights do not fit their inputs");
                layer.weights.insert(layer.weights.end(), values.begin(), values.end());
            }
            layer.bias = node["bias"].as<std::vector<double>>();
            if (layer.bias.empty() || layer.weights.size() != layer.bias.size() * width) {
                throw std::runtime_error(where + "one weight row per bias");
            }
            width = layer.bias.size();
            layers.push_back(std::move(layer));
        }
        if (layers.empty() || width != count) throw std::runtime_error(where + "last layer must give the bins");
        network.members.push_back(std::move(layers));
    }
    if (network.members.empty()) throw std::runtime_error(where + "no members");
    return network;
}

} // namespace

std::vector<double> ResidualNetwork::probabilities(const std::vector<double>& features) const
{
    std::vector<double> inputs;
    inputs.reserve(index.size() + missing.size());
    for (std::size_t i = 0; i < index.size(); ++i) {
        const double value = index[i] < features.size() ? features[index[i]] : std::nan("");
        inputs.push_back(std::isfinite(value) ? std::asinh((value - median[i]) / scale[i]) : 0.0);
    }
    for (const std::size_t i : missing) {
        const double value = index[i] < features.size() ? features[index[i]] : std::nan("");
        inputs.push_back(std::isfinite(value) ? 0.0 : 1.0);
    }
    std::vector<double> mean;
    for (const auto& layers : members) {
        std::vector<double> x = inputs;
        for (std::size_t l = 0; l < layers.size(); ++l) {
            const Layer& layer = layers[l];
            std::vector<double> y(layer.bias);
            for (std::size_t o = 0; o < y.size(); ++o) {
                const double* row = layer.weights.data() + o * layer.inputs;
                for (std::size_t i = 0; i < layer.inputs; ++i) y[o] += row[i] * x[i];
                if (l + 1 < layers.size()) y[o] = std::max(0.0, y[o]);
            }
            x = std::move(y);
        }
        // Softmax.
        const double top = *std::max_element(x.begin(), x.end());
        double total = 0.0;
        for (double& value : x) total += value = std::exp(value - top);
        if (mean.empty()) mean.assign(x.size(), 0.0);
        for (std::size_t k = 0; k < x.size(); ++k) mean[k] += x[k] / total / static_cast<double>(members.size());
    }
    return mean;
}

LearnedDelayConfig parseLearnedDelayConfig(const YAML::Node& timing, const YAML::Node& model,
                                           const YAML::Node& options)
{
    if (!model || !model["type"] || model["type"].as<std::string>() != "learned_delay_residual") {
        throw std::runtime_error("learned delay model: not a learned_delay_residual file (train_delay_model.py)");
    }
    LearnedDelayConfig config;
    config.hardware = parseHardwareTimingConfig(timing, options);
    config.export_features = config.hardware.export_features;
    config.hardware.export_features = true;  // the networks' inputs
    // At least this much of the hardware PDF: wider PDFs where the training timing ends.
    const double min_hardware_weight = options["min_hardware_weight"] ? options["min_hardware_weight"].as<double>() : 0.0;
    if (!(min_hardware_weight >= 0.0 && min_hardware_weight < 1.0)) {
        throw std::runtime_error("delay_model.min_hardware_weight must be in [0, 1)");
    }
    for (const auto& entry : model["groups"]) {
        const std::string name = entry.first.as<std::string>();
        config.networks.push_back(parseNetwork(entry.second, name));
        config.networks.back().hardware_weight = std::max(config.networks.back().hardware_weight, min_hardware_weight);
        for (const auto& channel : entry.second["channels"].as<std::vector<std::string>>()) {
            std::size_t i = 0;
            while (i < kTimingChannelCount && channel != timingChannelName(i)) ++i;
            if (i == kTimingChannelCount) throw std::runtime_error("learned delay model: unknown channel " + channel);
            config.network_of[i] = config.networks.size() - 1;
        }
    }
    return config;
}

LearnedDelayModel::LearnedDelayModel(const LearnedDelayConfig& config) : config_(config), hardware_(config.hardware)
{
}

TimingPrediction LearnedDelayModel::predict(const TimingMetadata& metadata)
{
    TimingPrediction prediction = hardware_.predict(metadata);
    const auto network = config_.network_of[hardware_.details().channel];
    if (network && prediction.delay && metadata.new_content && !metadata.duplicate && !metadata.out_of_order) {
        const ResidualNetwork& net = config_.networks[*network];
        const std::vector<double> p = net.probabilities(prediction.features);
        const double mean = prediction.delay->mean();
        std::vector<DelayHypothesis> hypotheses;
        for (std::size_t k = 0; k < p.size(); ++k) {
            hypotheses.push_back({std::max(0.0, mean + net.first + static_cast<double>(k) * net.width),
                                  (1.0 - net.hardware_weight) * p[k]});
        }
        for (const DelayHypothesis& h : prediction.delay->hypotheses()) {
            hypotheses.push_back({h.delay, net.hardware_weight * h.probability});
        }
        prediction.delay = std::make_shared<const DiscreteDelayDistribution>(
            DiscreteDelayDistribution(std::move(hypotheses)).pruned(config_.hardware.min_probability));
    }
    if (!config_.export_features) prediction.features.clear();
    count(prediction, hardware_.locked() && !hardware_.onEncoderClock(), hardware_.onEncoderClock());
    return prediction;
}

} // namespace crawler_estimator
