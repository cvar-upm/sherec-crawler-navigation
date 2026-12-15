// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

// Observations in the crawler_msgs standard (what crawler_tcp_interface's receiver publishes) -> raw gateway
// samples of the measurement manager. The standard has no gateway output counter, only the gateway time in whole
// milliseconds, and reports each motor on its own when its values changed. The adapter numbers the
// observations in the order they are passed and rebuilds the combined left/right motor status.

// One motor report (crawler_msgs/CrawlerMotor).
struct GatewayMotorReport
{
    TrackSide side{TrackSide::kLeft};
    std::uint64_t gateway_timestamp_ms{0};
    std::int32_t ticks{0};          // raw encoder counter, wraps around like the gateway's int32
    double velocity_rpm{0.0};
    double current{0.0};            // [A]
    double arrival{MeasurementManager::kUnknownTime};  // host arrival [s]
};

// Combined status rebuilt from the reports of one gateway frame, with the arrival of its first report.
struct GatewayMotorStatus
{
    RawMotorStatus status;
    double arrival{MeasurementManager::kUnknownTime};
};

class GatewayObservationAdapter
{
public:
    static double stamp(std::uint64_t gateway_timestamp_ms) { return 1e-3 * static_cast<double>(gateway_timestamp_ms); }

    RawVector3Sample vector(std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& vector);
    RawInclination inclination(std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& angles);

    // Pass the reports in arrival order. Consecutive reports of both tracks with the same gateway time came from
    // one gateway frame and make one status; otherwise the other track repeats its last report (invalid before its
    // first). A reported track's encoder is fresh when its ticks or rpm changed, its current when the current
    // changed (a receiver may also report on a current or voltage change alone).
    std::vector<GatewayMotorStatus> motors(const std::vector<GatewayMotorReport>& reports);

    // Sequence of the last sample made.
    std::uint64_t lastSequence() const { return sequence_; }

private:
    void apply(const GatewayMotorReport& report);

    std::uint64_t sequence_{0};
    std::array<RawMotorChannel, 2> channels_{};
    std::array<std::optional<std::int32_t>, 2> last_ticks_{};
    std::array<std::int64_t, 2> positions_{};  // unwrapped encoder counts
};

// The observations of all streams read in one cycle, passed to the adapter and on to the measurement manager in
// arrival order: the samples are numbered as they arrived (the order the offline replay uses), whatever order the
// streams are read in. Equal arrival times are ordered by measurement kind, then motor id.
class GatewayObservationBatch
{
public:
    // kind: kGyroscope, kImuSpecificForce or kSpecificForce.
    void addVector(MeasurementKind kind, std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& vector,
                   double arrival)
    {
        entries_.push_back({kind, gateway_timestamp_ms, vector, {}, 0, arrival});
    }
    void addInclination(std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& angles, double arrival)
    {
        entries_.push_back({MeasurementKind::kInclinometer, gateway_timestamp_ms, angles, {}, 0, arrival});
    }
    void addMotor(const GatewayMotorReport& report, std::uint32_t motor_id)
    {
        entries_.push_back({MeasurementKind::kMotorEncoder, report.gateway_timestamp_ms, {}, report, motor_id,
                            report.arrival});
    }

    bool empty() const { return entries_.empty(); }

    // Passes the observations to `manager` (addGyroscope, addImuAcceleration, addInclinometerAcceleration,
    // addInclination, addMotorStatus) and empties the batch. Consecutive motor reports go to the adapter together,
    // so the two tracks of one gateway frame make one status.
    template <typename Manager>
    void flush(GatewayObservationAdapter& adapter, Manager& manager);

private:
    struct Entry
    {
        MeasurementKind kind;
        std::uint64_t gateway_timestamp_ms;
        Eigen::Vector3d values;
        GatewayMotorReport motor;
        std::uint32_t motor_id;
        double arrival;
    };

    std::vector<Entry> entries_;
};

template <typename Manager>
void GatewayObservationBatch::flush(GatewayObservationAdapter& adapter, Manager& manager)
{
    std::stable_sort(entries_.begin(), entries_.end(), [](const Entry& lhs, const Entry& rhs) {
        if (lhs.arrival != rhs.arrival) return lhs.arrival < rhs.arrival;
        if (lhs.kind != rhs.kind) return static_cast<int>(lhs.kind) < static_cast<int>(rhs.kind);
        return lhs.motor_id < rhs.motor_id;
    });
    std::vector<GatewayMotorReport> motors;
    const auto flush_motors = [&]() {
        for (const GatewayMotorStatus& motor : adapter.motors(motors)) manager.addMotorStatus(motor.status, motor.arrival);
        motors.clear();
    };
    for (const Entry& entry : entries_) {
        if (entry.kind == MeasurementKind::kMotorEncoder) {
            motors.push_back(entry.motor);
            continue;
        }
        flush_motors();
        switch (entry.kind) {
        case MeasurementKind::kGyroscope:
            manager.addGyroscope(adapter.vector(entry.gateway_timestamp_ms, entry.values), entry.arrival);
            break;
        case MeasurementKind::kImuSpecificForce:
            manager.addImuAcceleration(adapter.vector(entry.gateway_timestamp_ms, entry.values), entry.arrival);
            break;
        case MeasurementKind::kSpecificForce:
            manager.addInclinometerAcceleration(adapter.vector(entry.gateway_timestamp_ms, entry.values), entry.arrival);
            break;
        case MeasurementKind::kInclinometer:
            manager.addInclination(adapter.inclination(entry.gateway_timestamp_ms, entry.values), entry.arrival);
            break;
        case MeasurementKind::kMotorEncoder:
            break;
        }
    }
    flush_motors();
    entries_.clear();
}

} // namespace crawler_estimator
