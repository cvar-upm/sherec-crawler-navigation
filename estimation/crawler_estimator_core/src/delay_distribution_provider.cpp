// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/delay_distribution_provider.hpp"

#include <stdexcept>

#include "crawler_estimator_core/hardware_timing_model.hpp"
#include "crawler_estimator_core/learned_delay_model.hpp"
#include "crawler_estimator_core/sample_identity.hpp"
#include "crawler_estimator_core/static_delay_model.hpp"

namespace crawler_estimator
{

namespace
{

// No delay PDF, only the sample ids.
class GatewayDelayModel final : public DelayDistributionProvider
{
public:
    TimingPrediction predict(const TimingMetadata& metadata) override
    {
        TimingPrediction prediction{nullptr, identity_.id(metadata), {}};
        count(prediction);
        return prediction;
    }

private:
    SampleIdentity identity_;
};

} // namespace

TimingMetadata timingMetadata(const ManagedMeasurement& measurement, std::optional<TrackSide> track)
{
    TimingMetadata metadata;
    metadata.kind = measurement.kind();
    metadata.track = track;
    metadata.gateway_stamp = measurement.time.gateway_stamp;
    metadata.sequence = measurement.sequence;
    metadata.duplicate = measurement.duplicate;
    metadata.out_of_order = measurement.out_of_order;
    if (track) {
        // Without telemetry every message is new.
        const auto& telemetry = measurement.motor_telemetry;
        if (telemetry) {
            const MotorSideTelemetry& side = *track == TrackSide::kLeft ? telemetry->left : telemetry->right;
            metadata.new_content = side.encoder_new;
            metadata.encoder_position = side.position;
            metadata.encoder_rpm = side.rpm;
        }
    } else {
        metadata.new_content = !measurement.repeated_values;
    }
    return metadata;
}

void annotateTiming(DelayDistributionProvider& provider, ManagedMeasurement& measurement)
{
    if (measurement.origin != MeasurementOrigin::kSensor) return;
    MeasurementTime& time = measurement.time;
    if (measurement.kind() == MeasurementKind::kMotorEncoder) {
        for (const TrackSide side : {TrackSide::kLeft, TrackSide::kRight}) {
            const std::size_t i = side == TrackSide::kLeft ? 0 : 1;
            TimingPrediction prediction = provider.predict(timingMetadata(measurement, side));
            time.track_delays[i] = std::move(prediction.delay);
            time.track_sample_ids[i] = prediction.sample_id;
            time.track_timing_features[i] = std::move(prediction.features);
        }
    } else {
        TimingPrediction prediction = provider.predict(timingMetadata(measurement));
        time.delay = std::move(prediction.delay);
        time.sample_id = prediction.sample_id;
        time.timing_features = std::move(prediction.features);
    }
}

DelayModelSetup parseDelayModel(const YAML::Node& node, const std::string& base_directory)
{
    DelayModelSetup setup;
    if (!node) return setup;
    const std::string type = node["type"] ? node["type"].as<std::string>() : "none";
    if (type == "none") return setup;
    if (type == "gateway") {
        setup.type = DelayModelSetup::Type::kGateway;
        return setup;
    }
    if (type != "static" && type != "hardware" && type != "learned") {
        throw std::runtime_error("delay_model.type must be none, gateway, static, hardware or learned");
    }

    setup.type = type == "hardware" ? DelayModelSetup::Type::kHardware
                 : type == "learned" ? DelayModelSetup::Type::kLearned
                                     : DelayModelSetup::Type::kStatic;
    setup.config = YAML::Clone(node);
    const auto load = [&](const char* key) {
        std::string path = node[key] ? node[key].as<std::string>() : "";
        if (path.empty()) throw std::runtime_error("delay_model: type " + type + " needs a " + key);
        if (path.front() != '/' && !base_directory.empty()) path = base_directory + "/" + path;
        return YAML::LoadFile(path);
    };
    if (setup.hasTiming()) setup.config["timing"] = load("timing_file");
    else setup.config["pdfs"] = load("pdf_file")["channels"];
    if (setup.type == DelayModelSetup::Type::kLearned) setup.config["model"] = load("model_file");
    makeDelayProvider(setup);  // checks the config
    return setup;
}

std::unique_ptr<DelayDistributionProvider> makeDelayProvider(const DelayModelSetup& setup)
{
    switch (setup.type) {
    case DelayModelSetup::Type::kGateway:
        return std::make_unique<GatewayDelayModel>();
    case DelayModelSetup::Type::kStatic:
        return std::make_unique<StaticDelayModel>(setup.config["pdfs"], parseStaticDelayModelConfig(setup.config));
    case DelayModelSetup::Type::kHardware:
        return std::make_unique<HardwareTimingModel>(parseHardwareTimingConfig(setup.config["timing"], setup.config));
    case DelayModelSetup::Type::kLearned:
        return std::make_unique<LearnedDelayModel>(
            parseLearnedDelayConfig(setup.config["timing"], setup.config["model"], setup.config));
    case DelayModelSetup::Type::kNone:
        break;
    }
    return nullptr;
}

} // namespace crawler_estimator
