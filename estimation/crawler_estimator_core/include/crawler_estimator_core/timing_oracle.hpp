#pragma once

#include "crawler_estimator_core/measurement_manager.hpp"

namespace crawler_estimator
{

// Attaches the physical sampling times to measurements. Offline oracle only.
class TimingOracle
{
public:
    virtual ~TimingOracle() = default;

    // Fills measurement.time.sample / track_samples where known.
    virtual void annotate(ManagedMeasurement& measurement) const = 0;
};

} // namespace crawler_estimator
