// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_estimator_core/process_model.hpp"
#include "crawler_estimator_core/math.hpp"

#include <cmath>
#include <Eigen/Core>

namespace crawler_estimator
{

namespace
{

// Downhill slide per turned angle on a vertical wall (y = up the plane): along sin(yaw) forward + across
// cos(yaw) left.
Eigen::Vector2d slidePerAngle(double yaw, const TurnSlide& slide)
{
    const double s = std::sin(yaw);
    const double c = std::cos(yaw);
    return {(slide.across - slide.along) * s * c, -(slide.along * s * s + slide.across * c * c)};
}

// Turn rate that slides, |r| softly less the deadband, and its derivative.
double slidingRate(double yaw_rate, const TurnSlide& slide)
{
    const double r0 = slide.rate_deadband;
    return r0 > 0.0 ? std::hypot(yaw_rate, r0) - r0 : std::abs(yaw_rate);
}

double slidingRateDerivative(double yaw_rate, const TurnSlide& slide)
{
    const double r0 = slide.rate_deadband;
    if (r0 > 0.0) return yaw_rate / std::hypot(yaw_rate, r0);
    return yaw_rate > 0.0 ? 1.0 : yaw_rate < 0.0 ? -1.0 : 0.0;
}

// Plane velocity of the slide: the sliding rate times sin(inclination) times the above.
Eigen::Vector2d slideVelocity(const StateVector& state, const TurnSlide& slide)
{
    const double rate = slidingRate(state[kYawRate], slide) * std::sin(state[kHullInclination]);
    return rate * slidePerAngle(state[kYawHull], slide);
}

// Constant forward acceleration and yaw rate over dt, also backwards.
StateVector move(const StateVector& state, double dt, const TurnSlide& slide)
{
    StateVector predicted = state;
    const double yaw = state[kYawHull];
    const double velocity = state[kForwardVelocity];
    const double yaw_rate = state[kYawRate];
    const Eigen::Vector2d sliding = slideVelocity(state, slide);

    predicted[kXHull] += (velocity * std::cos(yaw) + sliding.x()) * dt;
    predicted[kYHull] += (velocity * std::sin(yaw) + sliding.y()) * dt;
    predicted[kYawHull] = wrapAngle(yaw + yaw_rate * dt);
    predicted[kForwardVelocity] += state[kForwardAcceleration] * dt;

    return predicted;
}

StateCovariance moveJacobian(const StateVector& state, double dt, const TurnSlide& slide)
{
    StateCovariance F = StateCovariance::Identity();
    const double yaw = state[kYawHull];
    const double velocity = state[kForwardVelocity];

    F(kXHull, kYawHull) = -velocity * std::sin(yaw) * dt;
    F(kXHull, kForwardVelocity) = std::cos(yaw) * dt;
    F(kYHull, kYawHull) = velocity * std::cos(yaw) * dt;
    F(kYHull, kForwardVelocity) = std::sin(yaw) * dt;
    F(kYawHull, kYawRate) = dt;
    F(kForwardVelocity, kForwardAcceleration) = dt;

    const double yaw_rate = state[kYawRate];
    const double inclination = state[kHullInclination];
    if ((slide.along != 0.0 || slide.across != 0.0) && yaw_rate != 0.0) {
        const double rate = slidingRate(yaw_rate, slide) * std::sin(inclination);
        const double dyaw_x = (slide.across - slide.along) * std::cos(2.0 * yaw);
        const double dyaw_y = (slide.across - slide.along) * std::sin(2.0 * yaw);
        F(kXHull, kYawHull) += rate * dyaw_x * dt;
        F(kYHull, kYawHull) += rate * dyaw_y * dt;
        const Eigen::Vector2d sliding = slidePerAngle(yaw, slide);
        const double drate = slidingRateDerivative(yaw_rate, slide) * std::sin(inclination);
        const double dinclination = slidingRate(yaw_rate, slide) * std::cos(inclination);
        F(kXHull, kYawRate) += sliding.x() * drate * dt;
        F(kYHull, kYawRate) += sliding.y() * drate * dt;
        F(kXHull, kHullInclination) += sliding.x() * dinclination * dt;
        F(kYHull, kHullInclination) += sliding.y() * dinclination * dt;
    }

    return F;
}

} // namespace

StateVector ProcessModel::propagate(const StateVector& state, const double dt, const TurnSlide& slide)
{
    return dt <= 0.0 ? state : move(state, dt, slide);
}

StateCovariance ProcessModel::jacobian(const StateVector& state, double dt, const TurnSlide& slide)
{
    return dt <= 0.0 ? StateCovariance::Identity().eval() : moveJacobian(state, dt, slide);
}

StateVector ProcessModel::derivative(const StateVector& state, const TurnSlide& slide)
{
    StateVector rate = StateVector::Zero();
    const Eigen::Vector2d sliding = slideVelocity(state, slide);
    rate[kXHull] = state[kForwardVelocity] * std::cos(state[kYawHull]) + sliding.x();
    rate[kYHull] = state[kForwardVelocity] * std::sin(state[kYawHull]) + sliding.y();
    rate[kYawHull] = state[kYawRate];
    rate[kForwardVelocity] = state[kForwardAcceleration];
    return rate;
}

StateVector ProcessModel::lagged(const StateVector& state, double lag)
{
    return lag == 0.0 ? state : move(state, -lag, TurnSlide{});
}

StateCovariance ProcessModel::laggedJacobian(const StateVector& state, double lag)
{
    return lag == 0.0 ? StateCovariance::Identity().eval() : moveJacobian(state, -lag, TurnSlide{});
}

StateCovariance ProcessModel::processNoise(const StateVector& state, double dt, const ProcessNoise& noise,
                                           const TurnSlide& slide_input)
{
    StateCovariance Q = StateCovariance::Zero();

    if (dt <= 0.0) return Q;

    const double yaw = state[kYawHull];
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    // Continuous white noise integrated over dt.
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;

    // Forward jerk drives (distance along the heading, v, a).
    const double q_jerk = noise.forward_jerk_std * noise.forward_jerk_std;
    const double ss = q_jerk * dt2 * dt3 / 20.0;
    const double sv = q_jerk * dt2 * dt2 / 8.0;
    const double sa = q_jerk * dt3 / 6.0;
    Q(kXHull, kXHull) = c * c * ss;
    Q(kXHull, kYHull) = Q(kYHull, kXHull) = c * s * ss;
    Q(kYHull, kYHull) = s * s * ss;
    Q(kXHull, kForwardVelocity) = Q(kForwardVelocity, kXHull) = c * sv;
    Q(kYHull, kForwardVelocity) = Q(kForwardVelocity, kYHull) = s * sv;
    Q(kXHull, kForwardAcceleration) = Q(kForwardAcceleration, kXHull) = c * sa;
    Q(kYHull, kForwardAcceleration) = Q(kForwardAcceleration, kYHull) = s * sa;
    Q(kForwardVelocity, kForwardVelocity) = q_jerk * dt3 / 3.0;
    Q(kForwardVelocity, kForwardAcceleration) = Q(kForwardAcceleration, kForwardVelocity) = q_jerk * dt2 / 2.0;
    Q(kForwardAcceleration, kForwardAcceleration) = q_jerk * dt;

    // Yaw acceleration drives (yaw, yaw rate).
    const double q_yaw = noise.yaw_acceleration_std * noise.yaw_acceleration_std;
    Q(kYawHull, kYawHull) = q_yaw * dt3 / 3.0;
    Q(kYawHull, kYawRate) = Q(kYawRate, kYawHull) = q_yaw * dt2 / 2.0;
    Q(kYawRate, kYawRate) = q_yaw * dt;

    // Slide while turning on a slope: per turned angle, independent of the turn rate and the forward speed
    // (simulator), in both plane directions.
    const double tilt = std::sin(state[kHullInclination]);
    const double slide = noise.turn_slide_std * slide_input.noise_scale * tilt * tilt;
    if (slide > 0.0) {
        const double q = slide * slide * std::abs(state[kYawRate]) * dt;
        Q(kXHull, kXHull) += q;
        Q(kYHull, kYHull) += q;
    }

    // Random walks.
    Q(kGyroBiasZ, kGyroBiasZ) = noise.gyro_bias_walk_std * noise.gyro_bias_walk_std * dt;
    Q(kHullInclination, kHullInclination) = noise.inclination_walk_std * noise.inclination_walk_std * dt;

    return Q;
}

} // namespace crawler_estimator