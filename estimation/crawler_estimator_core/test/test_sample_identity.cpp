// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_estimator_core/delay_distribution_provider.hpp"
#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/sample_identity.hpp"

#include <tuple>
#include <vector>

namespace ce = crawler_estimator;

namespace
{

ce::TimingMetadata sensor(ce::MeasurementKind kind, bool new_content)
{
    ce::TimingMetadata metadata;
    metadata.kind = kind;
    metadata.new_content = new_content;
    return metadata;
}

ce::TimingMetadata track(ce::TrackSide side, bool new_content)
{
    ce::TimingMetadata metadata = sensor(ce::MeasurementKind::kMotorEncoder, new_content);
    metadata.track = side;
    return metadata;
}

ce::RawVector3Sample gyro(double stamp, std::uint64_t sequence, const Eigen::Vector3d& vector)
{
    ce::RawVector3Sample sample;
    sample.stamp = stamp;
    sample.sequence = sequence;
    sample.vector = vector;
    return sample;
}

ce::ManagedMeasurement motor(bool left_fresh, bool right_fresh)
{
    ce::ManagedMeasurement measurement;
    measurement.payload = ce::MotorEncoderMeasurement{};
    measurement.motor_telemetry.emplace();
    measurement.motor_telemetry->left.encoder_fresh = left_fresh;
    measurement.motor_telemetry->right.encoder_fresh = right_fresh;
    measurement.motor_telemetry->left.encoder_new = left_fresh;
    measurement.motor_telemetry->right.encoder_new = right_fresh;
    return measurement;
}

}  // namespace

TEST(SampleIdentity, ManagerMarksRepeatedValues)
{
    ce::MeasurementManager manager{ce::MeasurementManagerConfig{}};
    manager.addGyroscope(gyro(0.01, 1, {0.1, 0.2, 0.3}));
    manager.addGyroscope(gyro(0.02, 2, {0.1, 0.2, 0.3}));
    manager.addGyroscope(gyro(0.03, 3, {0.1, 0.2, 0.4}));
    // Equal in z only: a new sample.
    manager.addGyroscope(gyro(0.04, 4, {0.0, 0.2, 0.4}));
    const auto batch = manager.takeReady();
    ASSERT_EQ(batch.size(), 4u);
    EXPECT_FALSE(batch[0].repeated_values);
    EXPECT_TRUE(batch[1].repeated_values);
    EXPECT_FALSE(batch[2].repeated_values);
    EXPECT_FALSE(batch[3].repeated_values);
    EXPECT_TRUE(ce::timingMetadata(batch[0]).new_content);
    EXPECT_FALSE(ce::timingMetadata(batch[1]).new_content);
}

TEST(SampleIdentity, NewContentIsANewSample)
{
    ce::SampleIdentity identity;
    const auto first = identity.id(sensor(ce::MeasurementKind::kGyroscope, true));
    EXPECT_EQ(identity.id(sensor(ce::MeasurementKind::kGyroscope, false)), first);
    EXPECT_GT(identity.id(sensor(ce::MeasurementKind::kGyroscope, true)), first);
    // Streams and tracks are separate.
    EXPECT_EQ(identity.id(sensor(ce::MeasurementKind::kImuSpecificForce, true)), 1u);
    EXPECT_EQ(identity.id(track(ce::TrackSide::kLeft, true)), 1u);
    EXPECT_EQ(identity.id(track(ce::TrackSide::kRight, true)), 1u);
    EXPECT_EQ(identity.id(track(ce::TrackSide::kLeft, false)), 1u);
}

// Left track new per message (manager), from (fresh, counts, rpm).
std::vector<bool> newEncoderSamples(const std::vector<std::tuple<bool, std::int64_t, double>>& messages)
{
    ce::MeasurementManager manager{ce::MeasurementManagerConfig{}};
    std::uint64_t sequence = 0;
    for (const auto& [fresh, counts, rpm] : messages) {
        ce::RawMotorStatus raw;
        raw.stamp = 0.1 * static_cast<double>(++sequence);
        raw.sequence = sequence;
        raw.left = {true, fresh, rpm, false, false, 0.0, counts};
        raw.right = {true, false, 0.0, false, false, 0.0, 0};
        manager.addMotorStatus(raw);
    }
    std::vector<bool> result;
    for (const auto& measurement : manager.takeReady()) {
        if (measurement.motor_telemetry && measurement.origin == ce::MeasurementOrigin::kSensor) {
            result.push_back(measurement.motor_telemetry->left.encoder_new);
        }
    }
    return result;
}

TEST(SampleIdentity, ManagerMarksResentEncoderSamples)
{
    // Fresh, but the previous sample again.
    EXPECT_EQ(newEncoderSamples({{true, 1000, 600.0}, {true, 2638, 600.0}, {true, 2638, 600.0}, {true, 4276, 600.0}}),
              (std::vector<bool>{true, true, false, true}));
}

TEST(SampleIdentity, ManagerMarksAnEncoderSampleAtItsFirstMessage)
{
    // The gateway forwards the sample before the message its TPDO triggers: that message is a measurement. The
    // initial value is no sample; unchanged stale messages are none.
    EXPECT_EQ(newEncoderSamples({{false, 0, 0.0}, {true, 1000, 600.0}, {false, 2638, 600.0}, {true, 2638, 600.0},
                                 {false, 2638, 600.0}}),
              (std::vector<bool>{true, true, false}));
}

TEST(SampleIdentity, NoSampleBeforeTheFirstNewContent)
{
    // The first motor messages carry the initial value of a track whose TPDO has not come yet.
    ce::SampleIdentity identity;
    EXPECT_FALSE(identity.id(track(ce::TrackSide::kLeft, false)));
    EXPECT_EQ(identity.id(track(ce::TrackSide::kLeft, true)), 1u);
    EXPECT_EQ(identity.id(track(ce::TrackSide::kLeft, false)), 1u);
}

TEST(SampleIdentity, MotorTrackIsNewWhenItTriggeredTheMessage)
{
    const ce::ManagedMeasurement message = motor(true, false);
    EXPECT_TRUE(ce::timingMetadata(message, ce::TrackSide::kLeft).new_content);
    EXPECT_FALSE(ce::timingMetadata(message, ce::TrackSide::kRight).new_content);

    const auto provider = ce::makeDelayProvider(ce::parseDelayModel(YAML::Load("{type: gateway}"), ""));
    ASSERT_TRUE(provider);
    ce::ManagedMeasurement first = motor(true, true);
    ce::ManagedMeasurement left = motor(true, false);
    ce::annotateTiming(*provider, first);
    ce::annotateTiming(*provider, left);
    EXPECT_LT(*first.time.track_sample_ids[0], *left.time.track_sample_ids[0]);
    EXPECT_EQ(first.time.track_sample_ids[1], left.time.track_sample_ids[1]);
    EXPECT_FALSE(left.time.track_delays[0]);

    // Held speeds are no sample.
    ce::ManagedMeasurement held = motor(false, false);
    held.origin = ce::MeasurementOrigin::kSyntheticHold;
    ce::annotateTiming(*provider, held);
    EXPECT_FALSE(held.time.track_sample_ids[0]);
}
