// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/sample_identity.hpp"

namespace crawler_estimator
{

std::optional<std::uint64_t> SampleIdentity::id(const TimingMetadata& metadata)
{
    std::uint64_t& id = metadata.track ? track_ids_[*metadata.track == TrackSide::kLeft ? 0 : 1]
                                       : ids_[static_cast<std::size_t>(metadata.kind)];
    if (metadata.new_content) ++id;
    if (id == 0) return std::nullopt;
    return id;
}

} // namespace crawler_estimator
