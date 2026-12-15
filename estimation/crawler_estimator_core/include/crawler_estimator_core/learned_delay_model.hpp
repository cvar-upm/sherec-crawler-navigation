// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <optional>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/delay_distribution_provider.hpp"
#include "crawler_estimator_core/hardware_timing_model.hpp"

namespace crawler_estimator
{

// MLP ensemble of a sensor group (train_delay_model.py): timing features -> probabilities of residual bins, the
// mean over the members.
struct ResidualNetwork
{
    struct Layer
    {
        std::size_t inputs{0};
        std::vector<double> weights;  // outputs x inputs, row major
        std::vector<double> bias;
    };
    // Input i: asinh((features[index[i]] - median[i]) / scale[i]), 0 if missing; then per `missing` entry
    // (positions in `index`) 1 if missing, else 0.
    std::vector<std::size_t> index;  // in TimingFeatures::names()
    std::vector<double> median;
    std::vector<double> scale;
    std::vector<std::size_t> missing;
    std::vector<std::vector<Layer>> members;  // layers: ReLU between, softmax after the last
    double first{0.0};               // [s] center of the first bin
    double width{0.001};             // [s]
    double hardware_weight{0.0};     // of the hardware PDF in the mixture (its tails)

    std::vector<double> probabilities(const std::vector<double>& features) const;
};

struct LearnedDelayConfig
{
    HardwareTimingConfig hardware;
    std::vector<ResidualNetwork> networks;
    std::array<std::optional<std::size_t>, kTimingChannelCount> network_of;  // none: the hardware PDF
    bool export_features{false};
};

// Parses a hardware timing file, a learned model file and the options of the `delay_model` map.
LearnedDelayConfig parseLearnedDelayConfig(const YAML::Node& timing, const YAML::Node& model,
                                           const YAML::Node& options);

// Hardware timing model with a learned residual: for a new sample, delay = mean of the hardware PDF + the
// residual distribution of its sensor group given the timing features (the time-varying part; a level, i.e. a
// calibration error, is left to the time offset estimation), mixed with the hardware PDF. Repeats keep the
// hardware prediction.
class LearnedDelayModel final : public DelayDistributionProvider
{
public:
    explicit LearnedDelayModel(const LearnedDelayConfig& config);

    TimingPrediction predict(const TimingMetadata& metadata) override;

private:
    LearnedDelayConfig config_;
    HardwareTimingModel hardware_;
};

} // namespace crawler_estimator
