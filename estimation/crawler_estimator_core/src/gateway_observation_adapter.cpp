// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/gateway_observation_adapter.hpp"

namespace crawler_estimator
{

namespace
{

std::size_t index(TrackSide side) { return side == TrackSide::kLeft ? 0 : 1; }

} // namespace

RawVector3Sample GatewayObservationAdapter::vector(std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& vector)
{
    RawVector3Sample sample;
    sample.stamp = stamp(gateway_timestamp_ms);
    sample.sequence = ++sequence_;
    sample.vector = vector;
    return sample;
}

RawInclination GatewayObservationAdapter::inclination(std::uint64_t gateway_timestamp_ms, const Eigen::Vector3d& angles)
{
    RawInclination sample;
    sample.stamp = stamp(gateway_timestamp_ms);
    sample.sequence = ++sequence_;
    sample.angle_x = angles.x();
    sample.angle_y = angles.y();
    sample.angle_z = angles.z();
    return sample;
}

void GatewayObservationAdapter::apply(const GatewayMotorReport& report)
{
    const std::size_t i = index(report.side);
    RawMotorChannel& channel = channels_[i];
    // A report is also sent for a current or voltage change alone: only changed ticks or rpm are a new encoder
    // sample, only a changed current a new current.
    const bool encoder_new =
        !channel.encoder_valid || report.ticks != *last_ticks_[i] || report.velocity_rpm != channel.velocity_rpm;
    const bool current_new = !channel.current_valid || report.current != channel.current;

    // Unwrap the int32 counter: the difference to the previous report, modulo 2^32.
    if (last_ticks_[i]) {
        const auto delta = static_cast<std::int32_t>(static_cast<std::uint32_t>(report.ticks) -
                                                     static_cast<std::uint32_t>(*last_ticks_[i]));
        positions_[i] += delta;
    } else {
        positions_[i] = report.ticks;
    }
    last_ticks_[i] = report.ticks;

    channel.encoder_valid = true;
    channel.encoder_fresh = encoder_new;
    channel.velocity_rpm = report.velocity_rpm;
    channel.position = positions_[i];
    channel.current_valid = true;
    channel.current_fresh = current_new;
    channel.current = report.current;
}

std::vector<GatewayMotorStatus> GatewayObservationAdapter::motors(const std::vector<GatewayMotorReport>& reports)
{
    std::vector<GatewayMotorStatus> statuses;
    for (std::size_t first = 0; first < reports.size();) {
        std::size_t end = first + 1;
        if (end < reports.size() && reports[end].side != reports[first].side &&
            reports[end].gateway_timestamp_ms == reports[first].gateway_timestamp_ms) {
            ++end;
        }
        for (RawMotorChannel& channel : channels_) channel.encoder_fresh = channel.current_fresh = false;
        for (std::size_t k = first; k < end; ++k) apply(reports[k]);

        GatewayMotorStatus result;
        result.status.stamp = stamp(reports[first].gateway_timestamp_ms);
        result.status.sequence = ++sequence_;
        result.status.left = channels_[0];
        result.status.right = channels_[1];
        result.arrival = reports[first].arrival;
        statuses.push_back(result);
        first = end;
    }
    return statuses;
}

} // namespace crawler_estimator
