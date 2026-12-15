// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/sequential_ekf_estimator.hpp"

#include <type_traits>
#include <variant>

namespace crawler_estimator
{

void SequentialEkfEstimator::reset(double stamp, const StateVector& mean, const StateCovariance& covariance)
{
    filter_.reset(stamp, mean, covariance);
}

MeasurementResult SequentialEkfEstimator::process(const ManagedMeasurement& measurement)
{
    if (measurement.stamp() + 1.0e-12 < filter_.state().stamp) {
        return MeasurementResult::kTooOld;
    }
    const bool applied = std::visit(
        [this](const auto& payload) {
            using T = std::decay_t<decltype(payload)>;
            if constexpr (std::is_same_v<T, GyroscopeMeasurement>) {
                filter_.processGyroscope(payload);
                return true;
            } else if constexpr (std::is_same_v<T, MotorEncoderMeasurement>) {
                filter_.processMotorEncoder(payload);
                return true;
            } else if constexpr (std::is_same_v<T, InclinometerMeasurement>) {
                filter_.processInclinometer(payload);
                return true;
            } else if constexpr (std::is_same_v<T, ImuSpecificForceMeasurement>) {
                return filter_.processImuSpecificForce(payload);
            } else {
                return filter_.processSpecificForce(payload);
            }
        },
        measurement.payload);
    return applied ? MeasurementResult::kApplied : MeasurementResult::kGated;
}

} // namespace crawler_estimator
