// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/rotation_reference.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi =
    3.14159265358979323846;

} // namespace

TEST(
    RotationReference,
    GeneratesNPlusOneReferences)
{
    mpc::State current_state;
    current_state.x = 1.0;
    current_state.y = 2.0;
    current_state.yaw = 0.0;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            0.5 * kPi,
            parameters,
            0.02,
            10U);

    EXPECT_EQ(references.size(), 11U);
}

TEST(
    RotationReference,
    KeepsPositionFixedAndLinearVelocityZero)
{
    mpc::State current_state;
    current_state.x = 1.5;
    current_state.y = -0.7;
    current_state.yaw = 0.0;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            0.5 * kPi,
            parameters,
            0.02,
            20U);

    for (const mpc::Reference& reference :
         references) {
        EXPECT_DOUBLE_EQ(
            reference.state.x,
            current_state.x);

        EXPECT_DOUBLE_EQ(
            reference.state.y,
            current_state.y);

        EXPECT_DOUBLE_EQ(
            reference.input.linear_velocity,
            0.0);
    }
}

TEST(
    RotationReference,
    SelectsCorrectRotationDirection)
{
    const mpc::State current_state;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> positive =
        mpc::generateRotationReferenceHorizon(
            current_state,
            0.5 * kPi,
            parameters,
            0.02,
            5U);

    const std::vector<mpc::Reference> negative =
        mpc::generateRotationReferenceHorizon(
            current_state,
            -0.5 * kPi,
            parameters,
            0.02,
            5U);

    ASSERT_FALSE(positive.empty());
    ASSERT_FALSE(negative.empty());

    EXPECT_GT(
        positive.front().input.angular_velocity,
        0.0);

    EXPECT_LT(
        negative.front().input.angular_velocity,
        0.0);
}

TEST(
    RotationReference,
    UsesShortestDirectionAcrossAngleBoundary)
{
    mpc::State current_state;
    current_state.yaw =
        170.0 * kPi / 180.0;

    const double desired_yaw =
        -170.0 * kPi / 180.0;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            desired_yaw,
            parameters,
            0.02,
            5U);

    ASSERT_FALSE(references.empty());

    // From +170 degrees to -170 degrees, the shortest
    // motion is +20 degrees.
    EXPECT_GT(
        references.front().input.angular_velocity,
        0.0);
}

TEST(
    RotationReference,
    RespectsMaximumAngularVelocity)
{
    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::RotationReferenceParameters parameters;
    parameters.maximum_angular_velocity = 0.18;
    parameters.maximum_angular_deceleration = 0.25;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            kPi,
            parameters,
            0.02,
            100U);

    for (const mpc::Reference& reference :
         references) {
        EXPECT_LE(
            std::abs(
                reference.input.angular_velocity),
            parameters.maximum_angular_velocity +
                1.0e-12);
    }
}

TEST(
    RotationReference,
    ReducesSpeedNearTarget)
{
    mpc::RotationReferenceParameters parameters;
    parameters.maximum_angular_velocity = 0.18;
    parameters.maximum_angular_deceleration = 0.25;

    const double far_velocity =
        mpc::rotationBrakingVelocity(
            1.0,
            parameters);

    const double near_velocity =
        mpc::rotationBrakingVelocity(
            0.01,
            parameters);

    EXPECT_DOUBLE_EQ(
        far_velocity,
        parameters.maximum_angular_velocity);

    EXPECT_GT(near_velocity, 0.0);
    EXPECT_LT(near_velocity, far_velocity);

    EXPECT_NEAR(
        near_velocity,
        std::sqrt(2.0 * 0.25 * 0.01),
        1.0e-12);
}

TEST(
    RotationReference,
    ReachesAndHoldsDesiredYaw)
{
    mpc::State current_state;
    current_state.x = 1.0;
    current_state.y = 2.0;
    current_state.yaw = 0.0;

    const double desired_yaw =
        0.5 * kPi;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            desired_yaw,
            parameters,
            0.02,
            600U);

    ASSERT_FALSE(references.empty());

    const mpc::Reference& final_reference =
        references.back();

    EXPECT_NEAR(
        mpc::wrapAngle(
            final_reference.state.yaw -
            desired_yaw),
        0.0,
        1.0e-9);

    EXPECT_NEAR(
        final_reference.input.angular_velocity,
        0.0,
        1.0e-9);

    EXPECT_DOUBLE_EQ(
        final_reference.state.x,
        current_state.x);

    EXPECT_DOUBLE_EQ(
        final_reference.state.y,
        current_state.y);
}

TEST(
    RotationReference,
    RejectsInvalidParameters)
{
    const mpc::State current_state;

    mpc::RotationReferenceParameters parameters;
    parameters.maximum_angular_velocity = -0.1;

    EXPECT_THROW(
        mpc::generateRotationReferenceHorizon(
            current_state,
            1.0,
            parameters,
            0.02,
            10U),
        std::invalid_argument);

    parameters.maximum_angular_velocity = 0.18;
    parameters.maximum_angular_deceleration = 0.0;

    EXPECT_THROW(
        mpc::generateRotationReferenceHorizon(
            current_state,
            1.0,
            parameters,
            0.02,
            10U),
        std::invalid_argument);

    parameters.maximum_angular_velocity =
        std::numeric_limits<double>::infinity();
    parameters.maximum_angular_deceleration = 0.25;

    EXPECT_THROW(
        mpc::generateRotationReferenceHorizon(
            current_state,
            1.0,
            parameters,
            0.02,
            10U),
        std::invalid_argument);
}

TEST(
    RotationReference,
    YawAdvancesConsistentlyWithAngularVelocity)
{
    mpc::State current_state;
    current_state.yaw = 0.0;

    const double dt = 0.1;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            1.5,
            parameters,
            dt,
            200U);

    ASSERT_EQ(references.size(), 201U);

    for (std::size_t k = 0; k + 1 < references.size(); ++k) {
        const double yaw_step =
            mpc::wrapAngle(
                references[k + 1].state.yaw -
                references[k].state.yaw);

        EXPECT_LE(
            std::abs(yaw_step),
            std::abs(references[k].input.angular_velocity) * dt +
                1.0e-12)
            << "k = " << k;
    }

    EXPECT_NEAR(
        references[1].state.yaw,
        parameters.maximum_angular_velocity * dt,
        1.0e-12);
}

TEST(
    RotationReference,
    RejectsInvalidTimeStep)
{
    const mpc::State current_state;
    const mpc::RotationReferenceParameters parameters;

    EXPECT_THROW(
        mpc::generateRotationReferenceHorizon(
            current_state,
            1.0,
            parameters,
            0.0,
            10U),
        std::invalid_argument);

    const double invalid_yaw =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_THROW(
        mpc::generateRotationReferenceHorizon(
            current_state,
            invalid_yaw,
            parameters,
            0.02,
            10U),
        std::invalid_argument);
}

TEST(
    RotationReference,
    LimitsAngularVelocityToAvoidOneStepOvershoot)
{
    mpc::State current_state;
    current_state.yaw = 0.0;

    const double desired_yaw = 0.00125;
    const double dt = 0.1;

    const mpc::RotationReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateRotationReferenceHorizon(
            current_state,
            desired_yaw,
            parameters,
            dt,
            5U);

    ASSERT_GE(references.size(), 2U);

    const double expected_angular_velocity =
        desired_yaw / dt;

    EXPECT_NEAR(
        references.front()
            .input.angular_velocity,
        expected_angular_velocity,
        1.0e-12);

    EXPECT_NEAR(
        references[1].state.yaw,
        desired_yaw,
        1.0e-12);

    EXPECT_NEAR(
        references[1]
            .input.angular_velocity,
        0.0,
        1.0e-12);
}
