// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <gtest/gtest.h>
#include "crawler_mpc_controller/core/model.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1.0e-12;

Eigen::Vector3d nonlinearErrorStep(const Eigen::Vector3d& error, const mpc::Reference& reference, 
    const Eigen::Vector2d& delta_input, const double dt)
{
    const double reference_v = reference.input.linear_velocity;
    const double reference_w = reference.input.angular_velocity;
    const double actual_v = reference_v + delta_input(0);

    Eigen::Vector3d next = error;

    next(0) += dt * (reference_w * error(1) + actual_v * std::cos(error(2)) - reference_v);
    next(1) += dt * (-reference_w * error(0) +actual_v * std::sin(error(2)));
    next(2) += dt * delta_input(1);

    return next;
}

} // namespace

TEST(Model, MovesAlongPositiveXAtZeroYaw)
{
    mpc::State state;
    mpc::Input input;

    input.linear_velocity = 0.08;

    const mpc::State predicted =
        mpc::propagate(state, input, 0.1);

    EXPECT_NEAR(predicted.x, 0.008, kTolerance);
    EXPECT_NEAR(predicted.y, 0.0, kTolerance);
    EXPECT_NEAR(predicted.yaw, 0.0, kTolerance);
}

TEST(Model, MovesAlongPositiveYAtNinetyDegrees)
{
    mpc::State state;
    mpc::Input input;

    state.yaw = 0.5 * kPi;
    input.linear_velocity = 0.08;

    const mpc::State predicted = mpc::propagate(state, input, 0.1);

    EXPECT_NEAR(predicted.x, 0.0, kTolerance);
    EXPECT_NEAR(predicted.y, 0.008, kTolerance);
    EXPECT_NEAR(predicted.yaw, 0.5 * kPi, kTolerance);
}

TEST(Model, RotatesInPlace)
{
    mpc::State state;
    mpc::Input input;

    state.x = 1.0;
    state.y = 2.0;
    state.yaw = 0.5;

    input.linear_velocity = 0.0;
    input.angular_velocity = 0.18;

    const mpc::State predicted = mpc::propagate(state, input, 0.1);

    EXPECT_NEAR(predicted.x, 1.0, kTolerance);
    EXPECT_NEAR(predicted.y, 2.0, kTolerance);
    EXPECT_NEAR(predicted.yaw, 0.518, kTolerance);
}

TEST(Model, MovesBackward)
{
    mpc::State state;
    mpc::Input input;

    state.x = 1.0;
    state.y = 0.0;
    state.yaw = 0.0;

    input.linear_velocity = -0.08;

    const mpc::State predicted = mpc::propagate(state, input, 0.1);

    EXPECT_NEAR(predicted.x, 0.992, kTolerance);
    EXPECT_NEAR(predicted.y, 0.0, kTolerance);
    EXPECT_NEAR(predicted.yaw, 0.0, kTolerance);
}

TEST(Model, WrapsYawAcrossPositivePi)
{
    mpc::State state;
    mpc::Input input;

    state.yaw = kPi - 0.01;
    input.angular_velocity = 0.2;

    const mpc::State predicted = mpc::propagate(state, input, 0.1);

    EXPECT_NEAR(
        predicted.yaw,
        -kPi + 0.01,
        kTolerance);
}

TEST(Model, ZeroTimeKeepsStateUnchanged)
{
    mpc::State state;
    mpc::Input input;

    state.x = 1.0;
    state.y = -2.0;
    state.yaw = 0.4;

    input.linear_velocity = 0.08;
    input.angular_velocity = 0.18;

    const mpc::State predicted = mpc::propagate(state, input, 0.0);

    EXPECT_DOUBLE_EQ(predicted.x, state.x);
    EXPECT_DOUBLE_EQ(predicted.y, state.y);
    EXPECT_DOUBLE_EQ(predicted.yaw, state.yaw);
}

TEST(Model, TrackingErrorIsZeroAtReference)
{
    mpc::State state;
    mpc::Reference reference;

    state.x = 1.0;
    state.y = 2.0;
    state.yaw = 0.4;

    reference.state = state;

    const mpc::ErrorState error = mpc::trackingError(state, reference);

    EXPECT_NEAR(error.along, 0.0, kTolerance);
    EXPECT_NEAR(error.lateral, 0.0, kTolerance);
    EXPECT_NEAR(error.yaw, 0.0, kTolerance);
}

TEST(Model, PositiveXIsAlongWhenReferenceYawIsZero)
{
    mpc::State state;
    mpc::Reference reference;

    reference.state.x = 1.0;
    reference.state.y = 2.0;
    reference.state.yaw = 0.0;

    state.x = 2.0;
    state.y = 2.0;
    state.yaw = 0.0;

    const mpc::ErrorState error = mpc::trackingError(state, reference);

    EXPECT_NEAR(error.along, 1.0, kTolerance);
    EXPECT_NEAR(error.lateral, 0.0, kTolerance);
    EXPECT_NEAR(error.yaw, 0.0, kTolerance);
}

TEST(Model, PositiveYIsLeftWhenReferenceYawIsZero)
{
    mpc::State state;
    mpc::Reference reference;

    reference.state.x = 1.0;
    reference.state.y = 2.0;
    reference.state.yaw = 0.0;

    state.x = 1.0;
    state.y = 3.0;
    state.yaw = 0.0;

    const mpc::ErrorState error = mpc::trackingError(state, reference);

    EXPECT_NEAR(error.along, 0.0, kTolerance);
    EXPECT_NEAR(error.lateral, 1.0, kTolerance);
    EXPECT_NEAR(error.yaw, 0.0, kTolerance);
}

TEST(Model, PositiveYIsAlongWhenReferenceYawIsNinetyDegrees)
{
    mpc::State state;
    mpc::Reference reference;

    reference.state.x = 1.0;
    reference.state.y = 2.0;
    reference.state.yaw = 0.5 * kPi;

    state.x = 1.0;
    state.y = 3.0;
    state.yaw = 0.5 * kPi;

    const mpc::ErrorState error = mpc::trackingError(state, reference);

    EXPECT_NEAR(error.along, 1.0, kTolerance);
    EXPECT_NEAR(error.lateral, 0.0, kTolerance);
    EXPECT_NEAR(error.yaw, 0.0, kTolerance);
}

TEST(Model, TrackingYawErrorWrapsAcrossPi)
{
    mpc::State state;
    mpc::Reference reference;

    reference.state.yaw = kPi - 0.01;
    state.yaw = -kPi + 0.01;

    const mpc::ErrorState error =
        mpc::trackingError(state, reference);

    EXPECT_NEAR(error.yaw, 0.02, kTolerance);
}

TEST(Model, ZeroTimeProducesIdentityLinearModel)
{
    mpc::Reference reference;

    reference.input.linear_velocity = 0.08;
    reference.input.angular_velocity = 0.18;

    const mpc::LinearModel model =
        mpc::linearize(reference, 0.0);

    EXPECT_TRUE(model.A.isApprox(
        Eigen::Matrix3d::Identity(),
        kTolerance));

    EXPECT_TRUE(model.B.isZero(kTolerance));
}

TEST(Model, LinearizesStraightReference)
{
    mpc::Reference reference;

    reference.input.linear_velocity = 0.08;
    reference.input.angular_velocity = 0.0;

    const mpc::LinearModel model =
        mpc::linearize(reference, 0.1);

    EXPECT_NEAR(model.A(0, 0), 1.0, kTolerance);
    EXPECT_NEAR(model.A(1, 1), 1.0, kTolerance);
    EXPECT_NEAR(model.A(2, 2), 1.0, kTolerance);

    EXPECT_NEAR(model.A(0, 1), 0.0, kTolerance);
    EXPECT_NEAR(model.A(1, 0), 0.0, kTolerance);
    EXPECT_NEAR(model.A(1, 2), 0.008, kTolerance);

    EXPECT_NEAR(model.B(0, 0), 0.1, kTolerance);
    EXPECT_NEAR(model.B(2, 1), 0.1, kTolerance);
}

TEST(Model, LinearizesTurningReference)
{
    mpc::Reference reference;

    reference.input.linear_velocity = 0.08;
    reference.input.angular_velocity = 0.18;

    const mpc::LinearModel model =
        mpc::linearize(reference, 0.1);

    EXPECT_NEAR(model.A(0, 1), 0.018, kTolerance);
    EXPECT_NEAR(model.A(1, 0), -0.018, kTolerance);
    EXPECT_NEAR(model.A(1, 2), 0.008, kTolerance);

    EXPECT_NEAR(model.B(0, 0), 0.1, kTolerance);
    EXPECT_NEAR(model.B(2, 1), 0.1, kTolerance);
}

TEST(Model, LinearModelMatchesFiniteDifferenceJacobians)
{
    mpc::Reference reference;

    reference.input.linear_velocity = 0.08;
    reference.input.angular_velocity = 0.18;

    constexpr double dt = 0.1;
    constexpr double epsilon = 1.0e-6;
    constexpr double jacobian_tolerance = 1.0e-8;

    const mpc::LinearModel model = mpc::linearize(reference, dt);
    const Eigen::Vector3d zero_error = Eigen::Vector3d::Zero();
    const Eigen::Vector2d zero_input = Eigen::Vector2d::Zero();

    Eigen::Matrix3d numerical_A;

    for (int column = 0; column < 3; ++column) {
        Eigen::Vector3d positive_error = zero_error;
        Eigen::Vector3d negative_error = zero_error;

        positive_error(column) += epsilon;
        negative_error(column) -= epsilon;

        numerical_A.col(column) =
            (
                nonlinearErrorStep(
                    positive_error,
                    reference,
                    zero_input,
                    dt)
                -
                nonlinearErrorStep(
                    negative_error,
                    reference,
                    zero_input,
                    dt)
            ) / (2.0 * epsilon);
    }

    Eigen::Matrix<double, 3, 2> numerical_B;

    for (int column = 0; column < 2; ++column) {
        Eigen::Vector2d positive_input = zero_input;
        Eigen::Vector2d negative_input = zero_input;

        positive_input(column) += epsilon;
        negative_input(column) -= epsilon;

        numerical_B.col(column) =
            (
                nonlinearErrorStep(
                    zero_error,
                    reference,
                    positive_input,
                    dt)
                -
                nonlinearErrorStep(
                    zero_error,
                    reference,
                    negative_input,
                    dt)
            ) / (2.0 * epsilon);
    }

    EXPECT_LT(
        (model.A - numerical_A).cwiseAbs().maxCoeff(),
        jacobian_tolerance);

    EXPECT_LT(
        (model.B - numerical_B).cwiseAbs().maxCoeff(),
        jacobian_tolerance);
}


