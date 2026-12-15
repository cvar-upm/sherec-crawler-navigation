// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/discrete_delay_distribution.hpp"
#include "crawler_estimator_core/measurement_manager.hpp"

namespace crawler_estimator
{

// Online timing information of a sensor message, or of one track of a motor message: all a delay model sees.
struct TimingMetadata
{
    MeasurementKind kind{MeasurementKind::kGyroscope};
    std::optional<TrackSide> track;  // motor encoder
    double gateway_stamp{0.0};       // [s]
    std::uint64_t sequence{0};       // gateway output counter, shared by all streams
    bool duplicate{false};           // same sequence as the previous message of the stream
    bool out_of_order{false};        // older than one already released
    // A sample not seen before is possible: sensors: raw values differ from the previous message of the stream;
    // motor track: its TPDO triggered the message, with counts or speed other than its previous sample.
    bool new_content{true};
    // Motor track: encoder counts and speed of the sample (sample counter, if the driver sends it).
    std::optional<std::int64_t> encoder_position;
    double encoder_rpm{0.0};
};

struct TimingPrediction
{
    std::shared_ptr<const DiscreteDelayDistribution> delay;  // delay = gateway stamp - sampling time; null: none
    std::optional<std::uint64_t> sample_id;                 // equal ids = the same sample again
    std::vector<double> features;                           // for learning (TimingFeatures), if exported
};

// Counts of the predictions (diagnostics).
struct TimingStatistics
{
    std::uint64_t predictions{0};
    std::uint64_t lattice{0};        // conditioned on the sampling lattice
    std::uint64_t encoder_clock{0};  // on the encoder clock
    std::uint64_t hypotheses{0};     // summed over the predictions
};

// Delay PDF and sample identity of each message. Implementations: static PDFs per channel, a hardware timing model,
// a hardware timing model with a learned residual.
class DelayDistributionProvider
{
public:
    virtual ~DelayDistributionProvider() = default;

    // Called in gateway order for every sensor message (also duplicates and out of order ones).
    virtual TimingPrediction predict(const TimingMetadata& metadata) = 0;
    const TimingStatistics& statistics() const { return statistics_; }

protected:
    void count(const TimingPrediction& prediction, bool lattice = false, bool encoder_clock = false)
    {
        ++statistics_.predictions;
        statistics_.lattice += lattice;
        statistics_.encoder_clock += encoder_clock;
        if (prediction.delay) statistics_.hypotheses += prediction.delay->hypotheses().size();
    }

private:
    TimingStatistics statistics_;
};

// The metadata of a sensor message (`track` for motor messages).
TimingMetadata timingMetadata(const ManagedMeasurement& measurement, std::optional<TrackSide> track = std::nullopt);
// Asks the provider and stores its predictions in measurement.time; held measurements get none.
void annotateTiming(DelayDistributionProvider& provider, ManagedMeasurement& measurement);

// Parsed `delay_model` config.
struct DelayModelSetup
{
    enum class Type
    {
        kNone,     // measurements at their gateway stamps
        kGateway,  // at their gateway stamps, with online sample ids (SampleIdentity)
        kStatic,   // StaticDelayModel
        kHardware, // HardwareTimingModel
        kLearned,  // LearnedDelayModel
    };
    Type type{Type::kNone};
    YAML::Node config;  // the `delay_model` map, with its files loaded (pdfs / timing, model)
    // Hardware timing file loaded (hardware, learned).
    bool hasTiming() const { return type == Type::kHardware || type == Type::kLearned; }
};

// Parses the `delay_model` yaml map; relative files are found in `base_directory`.
DelayModelSetup parseDelayModel(const YAML::Node& node, const std::string& base_directory);
// Null for kNone.
std::unique_ptr<DelayDistributionProvider> makeDelayProvider(const DelayModelSetup& setup);

} // namespace crawler_estimator
