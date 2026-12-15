// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "crawler_estimator_core/estimator_state.hpp"
#include "crawler_estimator_core/measurements.hpp"

namespace crawler_estimator
{

class Estimator
{
public:
    virtual ~Estimator() = default;

    virtual void reset(
        double stamp,
        const StateVector& initial_mean,
        const StateCovariance& initial_covariance) = 0;

    virtual void predict(double stamp) = 0;

    virtual void processGyroscope(const GyroscopeMeasurement& measurement) = 0;

    virtual void processMotorEncoder(const MotorEncoderMeasurement& measurement) = 0;

    virtual void processInclinometer(const InclinometerMeasurement& measurement) = 0;

    virtual const PlanarHullState& state() const = 0;
};

} // namespace crawler_estimator