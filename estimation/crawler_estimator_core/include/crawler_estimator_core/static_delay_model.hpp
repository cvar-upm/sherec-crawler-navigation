// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <memory>
#include <optional>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/delay_distribution_provider.hpp"
#include "crawler_estimator_core/discrete_delay_distribution.hpp"
#include "crawler_estimator_core/sample_identity.hpp"

namespace crawler_estimator
{

struct StaticDelayModelConfig
{
    enum class Mode
    {
        kDistribution,  // every hypothesis
        kMean,          // one hypothesis at the mean delay
    };
    Mode mode{Mode::kDistribution};
    double shift{0.0};             // [s] added to every delay (mismatch studies)
    double spread{1.0};            // scale of the delays about their mean (mismatch studies)
    double min_probability{1e-3};  // smaller hypotheses are dropped
    bool sample_identity{true};    // online sample ids (SampleIdentity)
};

// Parses mode, shift, spread, min_probability and sample_identity of the `delay_model` yaml map.
StaticDelayModelConfig parseStaticDelayModelConfig(const YAML::Node& node);

// Fixed delay PDF per channel: gyro, accel, inclinometer, inclinometer_accel, motor_encoder_l, motor_encoder_r.
class StaticDelayModel final : public DelayDistributionProvider
{
public:
    // `pdfs`: the `channels` map of a delay PDF file (make_delay_pdf.py).
    StaticDelayModel(const YAML::Node& pdfs, const StaticDelayModelConfig& config);

    // The channel's PDF, and the online sample id.
    TimingPrediction predict(const TimingMetadata& metadata) override;

    std::shared_ptr<const DiscreteDelayDistribution> distribution(MeasurementKind kind) const;
    std::shared_ptr<const DiscreteDelayDistribution> track(TrackSide side) const;

private:
    std::array<std::shared_ptr<const DiscreteDelayDistribution>, kMeasurementKindCount> kinds_;
    std::array<std::shared_ptr<const DiscreteDelayDistribution>, 2> tracks_;
    std::optional<SampleIdentity> identity_;
};

} // namespace crawler_estimator
