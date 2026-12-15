// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/ekf_estimator.hpp"
#include "crawler_estimator_core/estimator_backend.hpp"

namespace crawler_estimator
{

// Sequential EKF: every measurement at its effective stamp, none older than the state.
class SequentialEkfEstimator final : public EstimatorBackend
{
public:
    explicit SequentialEkfEstimator(PlanarHullEkf filter) : filter_(std::move(filter)) {}

    void reset(double stamp, const StateVector& mean, const StateCovariance& covariance) override;
    MeasurementResult process(const ManagedMeasurement& measurement) override;
    void zeroYawRate(double variance) override { filter_.processZeroYawRate(variance); }
    void setTurnSlide(const TurnSlide& slide) override { filter_.setTurnSlide(slide); }
    const PlanarHullState& state() const override { return filter_.state(); }

private:
    PlanarHullEkf filter_;
};

} // namespace crawler_estimator
