#pragma once

#include <Eigen/Core>

#include "crawler_estimator_core/estimator_state.hpp"

namespace crawler_estimator
{

class GyroscopeModel
{
public:
    using MeasurementJacobian = Eigen::Matrix<double, 1, kStateSize>;
    static double predictMeasurement(const StateVector& state);

    static MeasurementJacobian jacobian();
};

}