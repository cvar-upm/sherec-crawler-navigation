#pragma once

#include <cmath>

namespace crawler_estimator
{
constexpr double kPi = 3.14159265358979323846;

inline double wrapAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

} // namespace crawler_estimator