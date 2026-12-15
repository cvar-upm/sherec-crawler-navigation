// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "crawler_estimator_core/gateway_observation_adapter.hpp"

namespace ce = crawler_estimator;

namespace
{

ce::GatewayMotorReport report(ce::TrackSide side, std::uint64_t ms, std::int32_t ticks, double rpm = 0.0,
                              double current = 0.0)
{
    ce::GatewayMotorReport r;
    r.arrival = 1e-3 * static_cast<double>(ms) + 0.002;
    r.side = side;
    r.gateway_timestamp_ms = ms;
    r.ticks = ticks;
    r.velocity_rpm = rpm;
    r.current = current;
    return r;
}

} // namespace

TEST(GatewayObservationAdapter, NumbersEverySampleInOrder)
{
    ce::GatewayObservationAdapter adapter;
    const ce::RawVector3Sample gyro = adapter.vector(1234, Eigen::Vector3d(1.0, 2.0, 3.0));
    const ce::RawInclination angles = adapter.inclination(1235, Eigen::Vector3d(0.1, 0.2, 0.3));
    const auto motors = adapter.motors({report(ce::TrackSide::kLeft, 1236, 10)});

    EXPECT_EQ(gyro.sequence, 1u);
    EXPECT_DOUBLE_EQ(gyro.stamp, 1.234);
    EXPECT_DOUBLE_EQ(gyro.vector.z(), 3.0);
    EXPECT_EQ(angles.sequence, 2u);
    EXPECT_DOUBLE_EQ(angles.angle_y, 0.2);
    ASSERT_EQ(motors.size(), 1u);
    EXPECT_EQ(motors[0].status.sequence, 3u);
    EXPECT_EQ(adapter.lastSequence(), 3u);
}

TEST(GatewayObservationAdapter, OneTrackReportRepeatsTheOther)
{
    ce::GatewayObservationAdapter adapter;
    auto first = adapter.motors({report(ce::TrackSide::kLeft, 100, 50, 12.0, 0.5)});
    ASSERT_EQ(first.size(), 1u);
    EXPECT_TRUE(first[0].status.left.encoder_valid);
    EXPECT_TRUE(first[0].status.left.encoder_fresh);
    EXPECT_TRUE(first[0].status.left.current_fresh);
    EXPECT_DOUBLE_EQ(first[0].status.left.velocity_rpm, 12.0);
    EXPECT_DOUBLE_EQ(first[0].status.left.current, 0.5);
    EXPECT_FALSE(first[0].status.right.encoder_valid);  // no report yet

    auto second = adapter.motors({report(ce::TrackSide::kRight, 110, -7, -3.0)});
    ASSERT_EQ(second.size(), 1u);
    EXPECT_TRUE(second[0].status.right.encoder_fresh);
    EXPECT_EQ(*second[0].status.right.position, -7);
    EXPECT_TRUE(second[0].status.left.encoder_valid);
    EXPECT_FALSE(second[0].status.left.encoder_fresh);
    EXPECT_FALSE(second[0].status.left.current_fresh);
    EXPECT_EQ(*second[0].status.left.position, 50);
    EXPECT_DOUBLE_EQ(second[0].status.stamp, 0.110);
}

TEST(GatewayObservationAdapter, MergesBothTracksOfOneFrame)
{
    ce::GatewayObservationAdapter adapter;
    const auto statuses = adapter.motors({report(ce::TrackSide::kRight, 200, 1), report(ce::TrackSide::kLeft, 200, 2),
                                          report(ce::TrackSide::kRight, 200, 3), report(ce::TrackSide::kRight, 201, 4)});
    // Right+left of one frame, then a right report that cannot pair with the next one (same track).
    ASSERT_EQ(statuses.size(), 3u);
    EXPECT_TRUE(statuses[0].status.left.encoder_fresh);
    EXPECT_TRUE(statuses[0].status.right.encoder_fresh);
    EXPECT_EQ(*statuses[0].status.left.position, 2);
    EXPECT_EQ(*statuses[0].status.right.position, 1);
    EXPECT_FALSE(statuses[1].status.left.encoder_fresh);
    EXPECT_EQ(*statuses[1].status.right.position, 3);
    EXPECT_EQ(*statuses[2].status.right.position, 4);
    EXPECT_DOUBLE_EQ(statuses[2].status.stamp, 0.201);
    EXPECT_DOUBLE_EQ(statuses[2].arrival, 0.203);
    EXPECT_EQ(statuses[2].status.sequence, 3u);
}

TEST(GatewayObservationAdapter, UnwrapsTheInt32Counter)
{
    constexpr std::int32_t kMax = std::numeric_limits<std::int32_t>::max();
    ce::GatewayObservationAdapter adapter;
    adapter.motors({report(ce::TrackSide::kLeft, 0, kMax - 1)});
    const auto forward = adapter.motors({report(ce::TrackSide::kLeft, 1, std::numeric_limits<std::int32_t>::min() + 2)});
    EXPECT_EQ(*forward[0].status.left.position, static_cast<std::int64_t>(kMax) + 3);
    const auto back = adapter.motors({report(ce::TrackSide::kLeft, 2, kMax)});
    EXPECT_EQ(*back[0].status.left.position, static_cast<std::int64_t>(kMax));
}

namespace
{

// What the batch passes on, in order: kind, sequence, gateway stamp, arrival, fresh tracks of a motor status.
struct Recorded
{
    std::string kind;
    std::uint64_t sequence;
    double stamp;
    double arrival;
    bool left_fresh{false};
    bool right_fresh{false};

    bool operator==(const Recorded& other) const
    {
        return kind == other.kind && sequence == other.sequence && stamp == other.stamp && arrival == other.arrival &&
               left_fresh == other.left_fresh && right_fresh == other.right_fresh;
    }
};

struct Recorder
{
    std::vector<Recorded> calls;

    void addGyroscope(const ce::RawVector3Sample& s, double a) { calls.push_back({"gyro", s.sequence, s.stamp, a}); }
    void addImuAcceleration(const ce::RawVector3Sample& s, double a) { calls.push_back({"imu", s.sequence, s.stamp, a}); }
    void addInclinometerAcceleration(const ce::RawVector3Sample& s, double a)
    {
        calls.push_back({"incl_accel", s.sequence, s.stamp, a});
    }
    void addInclination(const ce::RawInclination& s, double a) { calls.push_back({"incl", s.sequence, s.stamp, a}); }
    void addMotorStatus(const ce::RawMotorStatus& s, double a)
    {
        calls.push_back({"motor", s.sequence, s.stamp, a, s.left.encoder_fresh, s.right.encoder_fresh});
    }
};

ce::GatewayMotorReport motorReport(ce::TrackSide side, std::uint64_t ms, std::int32_t ticks, double arrival)
{
    ce::GatewayMotorReport r = report(side, ms, ticks);
    r.arrival = arrival;
    return r;
}

// One cycle's observations, added stream by stream in the given order.
std::vector<Recorded> flushInOrder(const std::vector<int>& streams)
{
    ce::GatewayObservationAdapter adapter;
    ce::GatewayObservationBatch batch;
    for (const int stream : streams) {
        switch (stream) {
        case 0: batch.addVector(ce::MeasurementKind::kGyroscope, 100, Eigen::Vector3d::UnitZ(), 0.1003); break;
        case 1: batch.addVector(ce::MeasurementKind::kImuSpecificForce, 99, Eigen::Vector3d::UnitX(), 0.1001); break;
        case 2:  // motor 1 (right) then motor 2 (left) of one frame, read from two windows
            batch.addMotor(motorReport(ce::TrackSide::kRight, 98, 10, 0.1002), 1);
            break;
        case 3: batch.addMotor(motorReport(ce::TrackSide::kLeft, 98, 20, 0.1002), 2); break;
        case 4: batch.addInclination(97, Eigen::Vector3d(0.1, 0.2, 0.3), 0.1000); break;
        case 5: batch.addVector(ce::MeasurementKind::kSpecificForce, 101, Eigen::Vector3d::UnitY(), 0.1004); break;
        }
    }
    Recorder recorder;
    batch.flush(adapter, recorder);
    EXPECT_TRUE(batch.empty());
    return recorder.calls;
}

} // namespace

TEST(GatewayObservationBatch, NumbersInArrivalOrderWhateverTheReadOrder)
{
    const std::vector<Recorded> expected = flushInOrder({4, 1, 2, 3, 0, 5});
    ASSERT_EQ(expected.size(), 5u);  // the two motor reports make one status
    EXPECT_EQ(expected[0].kind, "incl");
    EXPECT_EQ(expected[1].kind, "imu");
    EXPECT_EQ(expected[2].kind, "motor");
    EXPECT_TRUE(expected[2].left_fresh);
    EXPECT_TRUE(expected[2].right_fresh);
    EXPECT_EQ(expected[3].kind, "gyro");
    EXPECT_EQ(expected[4].kind, "incl_accel");
    for (std::size_t i = 0; i < expected.size(); ++i) EXPECT_EQ(expected[i].sequence, i + 1);

    // The order the plugin reads its inputs in, and others.
    for (const std::vector<int>& order : std::vector<std::vector<int>>{
             {0, 1, 2, 3, 4, 5}, {5, 4, 3, 2, 1, 0}, {3, 0, 5, 2, 4, 1}, {2, 3, 0, 1, 4, 5}}) {
        EXPECT_EQ(flushInOrder(order), expected);
    }
}

TEST(GatewayObservationAdapter, CurrentOnlyReportIsNoEncoderSample)
{
    ce::GatewayObservationAdapter adapter;
    adapter.motors({report(ce::TrackSide::kLeft, 100, 50, 12.0, 0.5)});
    // Same ticks and rpm, another current: a current (or voltage) TPDO.
    const auto current = adapter.motors({report(ce::TrackSide::kLeft, 200, 50, 12.0, 0.7)});
    ASSERT_EQ(current.size(), 1u);
    EXPECT_TRUE(current[0].status.left.encoder_valid);
    EXPECT_FALSE(current[0].status.left.encoder_fresh);
    EXPECT_TRUE(current[0].status.left.current_fresh);
    EXPECT_DOUBLE_EQ(current[0].status.left.current, 0.7);
    // Nothing of these changed: a voltage TPDO.
    const auto voltage = adapter.motors({report(ce::TrackSide::kLeft, 300, 50, 12.0, 0.7)});
    EXPECT_FALSE(voltage[0].status.left.encoder_fresh);
    EXPECT_FALSE(voltage[0].status.left.current_fresh);
    // The rpm alone changed: a new encoder sample.
    const auto rpm = adapter.motors({report(ce::TrackSide::kLeft, 400, 50, 13.0, 0.7)});
    EXPECT_TRUE(rpm[0].status.left.encoder_fresh);
}
