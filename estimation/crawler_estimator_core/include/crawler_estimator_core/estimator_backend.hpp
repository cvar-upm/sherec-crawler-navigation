// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/measurement_manager.hpp"
#include "crawler_estimator_core/process_model.hpp"

namespace crawler_estimator
{

enum class MeasurementResult
{
    kApplied,
    kGated,     // rejected by the chi-square gate
    kTooOld,    // older than the backend can apply
    kRepeated,  // its sample was applied before
};

// State estimator backend: applies (slip-corrected) measurements to the state.
// Measurements come in order of effective stamp, none older than state().stamp.
class EstimatorBackend
{
public:
    virtual ~EstimatorBackend() = default;

    virtual void reset(double stamp, const StateVector& mean, const StateCovariance& covariance) = 0;
    virtual MeasurementResult process(const ManagedMeasurement& measurement) = 0;
    // Zero angular rate update at standstill: yaw rate = 0 with this variance [(rad/s)^2], at the current state.
    virtual void zeroYawRate(double variance) = 0;
    // Turn slide of the process model from now on (e.g. from the contact context).
    virtual void setTurnSlide(const TurnSlide& slide) = 0;
    // Latest state, at the latest effective stamp.
    virtual const PlanarHullState& state() const = 0;
    // Estimated time offsets of sensor groups [s] and their std; empty if none.
    virtual Eigen::VectorXd timeOffsets() const { return {}; }
    virtual Eigen::VectorXd timeOffsetStd() const { return {}; }
    // Delay probability beyond what the backend can apply, summed over the measurements.
    virtual double probabilityBeyondLag() const { return 0.0; }
};

} // namespace crawler_estimator
