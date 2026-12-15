// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/slip_estimate.hpp"

namespace crawler_estimator
{

struct ManagedMeasurement;

// Slip estimator interface: observe() every measurement, estimate() before every encoder update.
class SlipEstimator
{
public:
    virtual ~SlipEstimator() = default;

    virtual void observe(const ManagedMeasurement& measurement, const PlanarHullState& state) = 0;
    virtual SlipEstimate estimate(double stamp, const PlanarHullState& state) = 0;
};

} // namespace crawler_estimator
