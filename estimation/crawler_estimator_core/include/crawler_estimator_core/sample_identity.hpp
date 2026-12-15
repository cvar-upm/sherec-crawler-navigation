// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "crawler_estimator_core/delay_distribution_provider.hpp"

namespace crawler_estimator
{

// Online sample identity: a message without new content repeats the previous sample of its stream
// (the gateway resends stale content). Before its first new content a stream has no sample (e.g. a motor track
// whose TPDO has not come yet: the initial value).
class SampleIdentity
{
public:
    std::optional<std::uint64_t> id(const TimingMetadata& metadata);

private:
    // Per measurement kind, and per motor track.
    std::array<std::uint64_t, kMeasurementKindCount> ids_{};
    std::array<std::uint64_t, 2> track_ids_{};
};

} // namespace crawler_estimator
