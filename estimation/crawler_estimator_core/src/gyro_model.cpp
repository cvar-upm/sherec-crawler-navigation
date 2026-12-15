// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/gyro_model.hpp"

namespace crawler_estimator
{

double GyroscopeModel::predictMeasurement(const StateVector& state)
{
    return state[kYawRate] + state[kGyroBiasZ];
}

GyroscopeModel::MeasurementJacobian GyroscopeModel::jacobian()
{
    MeasurementJacobian H = MeasurementJacobian::Zero();
    H(0, kYawRate) = 1.0;
    H(0, kGyroBiasZ) = 1.0;
    return H;
}

}