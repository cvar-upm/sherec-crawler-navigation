// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/reference.hpp"
#include "crawler_mpc_controller/core/incremental_lqr.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

std::vector<mpc::Reference> makeReferences()
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    return mpc::generateReferenceHorizon(
        path,
        0.0,
        0.08,
        0.1,
        20);
}

mpc::LqrWeights makeWeights()
{
    mpc::LqrWeights weights;

    weights.state_cost.setZero();
    weights.state_cost.diagonal() <<
        1.0, 20.0, 5.0;

    weights.input_cost.setZero();
    weights.input_cost.diagonal() <<
        0.1, 0.1;

    weights.terminal_cost =
        weights.state_cost;

    return weights;
}

mpc::IncrementalLqrWeights makeIncrementalWeights()
{
    mpc::IncrementalLqrWeights weights;

    weights.error_cost.setZero();
    weights.error_cost.diagonal() <<
        1.0, 20.0, 5.0;

    weights.correction_cost.setZero();
    weights.correction_cost.diagonal() <<
        0.1, 0.1;

    weights.change_cost.setZero();
    weights.change_cost.diagonal() <<
        1.0, 1.0;

    weights.terminal_cost =
        mpc::makeAugmentedStateCost(
            weights.error_cost,
            weights.correction_cost);

    return weights;
}

} // namespace

TEST(LqrController, ZeroErrorReturnsReferenceInput)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    const mpc::State state =
        references.front().state;

    const mpc::LqrControlResult result =
        mpc::computeLqrControl(
            state,
            references,
            0.1,
            makeWeights());

    EXPECT_NEAR(
        result.error.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.correction.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.command.linear_velocity,
        references.front().input.linear_velocity,
        kTolerance);

    EXPECT_NEAR(
        result.command.angular_velocity,
        references.front().input.angular_velocity,
        kTolerance);
}

TEST(LqrController, PositiveAlongErrorReducesLinearVelocity)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;

    const mpc::LqrControlResult result =
        mpc::computeLqrControl(
            state,
            references,
            0.1,
            makeWeights());

    EXPECT_GT(result.error(0), 0.0);
    EXPECT_LT(result.correction(0), 0.0);

    EXPECT_LT(
        result.command.linear_velocity,
        references.front().input.linear_velocity);
}

TEST(LqrController, PositiveYawErrorProducesNegativeAngularCorrection)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.yaw += 0.05;

    const mpc::LqrControlResult result =
        mpc::computeLqrControl(
            state,
            references,
            0.1,
            makeWeights());

    EXPECT_GT(result.error(2), 0.0);
    EXPECT_LT(result.correction(1), 0.0);
    EXPECT_LT(result.command.angular_velocity, 0.0);
}

TEST(LqrController, CommandEqualsReferencePlusCorrection)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;
    state.y += 0.02;
    state.yaw += 0.03;

    const mpc::LqrControlResult result =
        mpc::computeLqrControl(
            state,
            references,
            0.1,
            makeWeights());

    EXPECT_NEAR(
        result.command.linear_velocity,
        references.front().input.linear_velocity +
            result.correction(0),
        kTolerance);

    EXPECT_NEAR(
        result.command.angular_velocity,
        references.front().input.angular_velocity +
            result.correction(1),
        kTolerance);
}

TEST(LqrController, RejectsNonPositiveTimeStep)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    EXPECT_THROW(
        mpc::computeLqrControl(
            references.front().state,
            references,
            0.0,
            makeWeights()),
        std::invalid_argument);
}

TEST(LqrController, RejectsInsufficientReferences)
{
    const std::vector<mpc::Reference> references{
        makeReferences().front()
    };

    EXPECT_THROW(
        mpc::computeLqrControl(
            references.front().state,
            references,
            0.1,
            makeWeights()),
        std::invalid_argument);
}

TEST(LqrController, ClampPreservesInputInsideLimits)
{
    mpc::Input input;
    input.linear_velocity = 0.05;
    input.angular_velocity = -0.04;

    const mpc::Input limited =
        mpc::clampInput(
            input,
            mpc::ControlLimits{});

    EXPECT_NEAR(
        limited.linear_velocity,
        input.linear_velocity,
        kTolerance);

    EXPECT_NEAR(
        limited.angular_velocity,
        input.angular_velocity,
        kTolerance);
}

TEST(LqrController, ClampLimitsLinearVelocity)
{
    mpc::ControlLimits limits;

    mpc::Input upper;
    upper.linear_velocity = 1.0;

    mpc::Input lower;
    lower.linear_velocity = -1.0;

    EXPECT_NEAR(
        mpc::clampInput(upper, limits).linear_velocity,
        0.08,
        kTolerance);

    EXPECT_NEAR(
        mpc::clampInput(lower, limits).linear_velocity,
        -0.08,
        kTolerance);
}

TEST(LqrController, ClampLimitsAngularVelocity)
{
    mpc::ControlLimits limits;

    mpc::Input positive;
    positive.angular_velocity = 1.0;

    mpc::Input negative;
    negative.angular_velocity = -1.0;

    EXPECT_NEAR(
        mpc::clampInput(positive, limits).angular_velocity,
        0.075,
        kTolerance);

    EXPECT_NEAR(
        mpc::clampInput(negative, limits).angular_velocity,
        -0.075,
        kTolerance);
}

TEST(LqrController, ClampRejectsInvalidLimits)
{
    mpc::Input input;

    mpc::ControlLimits reversed;
    reversed.minimum_linear_velocity = 0.08;
    reversed.maximum_linear_velocity = -0.08;

    EXPECT_THROW(
        mpc::clampInput(input, reversed),
        std::invalid_argument);

    mpc::ControlLimits negative_angular;
    negative_angular.maximum_absolute_angular_velocity =
        -0.1;

    EXPECT_THROW(
        mpc::clampInput(input, negative_angular),
        std::invalid_argument);
}

TEST(IncrementalLqrController, ZeroErrorAndMemoryReturnReference)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    const mpc::State state =
        references.front().state;

    const Eigen::Vector2d previous_correction =
        Eigen::Vector2d::Zero();

    const mpc::IncrementalLqrControlResult result =
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            makeIncrementalWeights(),
            previous_correction);

    EXPECT_NEAR(result.error.norm(), 0.0, kTolerance);
    EXPECT_NEAR(
        result.correction_change.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.correction.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.command.linear_velocity,
        references.front().input.linear_velocity,
        kTolerance);

    EXPECT_NEAR(
        result.command.angular_velocity,
        references.front().input.angular_velocity,
        kTolerance);
}

TEST(IncrementalLqrController, AccumulatesCorrectionChange)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;
    state.y += 0.02;
    state.yaw += 0.03;

    Eigen::Vector2d previous_correction;
    previous_correction <<
        0.01,
        -0.02;

    const mpc::IncrementalLqrControlResult result =
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            makeIncrementalWeights(),
            previous_correction);

    EXPECT_TRUE(
        result.correction.isApprox(
            previous_correction +
                result.correction_change,
            kTolerance));

    EXPECT_NEAR(
        result.command.linear_velocity,
        references.front().input.linear_velocity +
            result.correction(0),
        kTolerance);

    EXPECT_NEAR(
        result.command.angular_velocity,
        references.front().input.angular_velocity +
            result.correction(1),
        kTolerance);
}

TEST(IncrementalLqrController, PositiveAlongErrorReducesVelocity)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;

    const mpc::IncrementalLqrControlResult result =
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            makeIncrementalWeights(),
            Eigen::Vector2d::Zero());

    EXPECT_GT(result.error(0), 0.0);
    EXPECT_LT(result.correction_change(0), 0.0);
    EXPECT_LT(result.correction(0), 0.0);
}

TEST(IncrementalLqrController, LargerChangeCostReducesCommandChange)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;
    state.y += 0.02;
    state.yaw += 0.03;

    mpc::IncrementalLqrWeights small_change_cost =
        makeIncrementalWeights();

    mpc::IncrementalLqrWeights large_change_cost =
        makeIncrementalWeights();

    small_change_cost.change_cost =
        0.1 * Eigen::Matrix2d::Identity();

    large_change_cost.change_cost =
        100.0 * Eigen::Matrix2d::Identity();

    const mpc::IncrementalLqrControlResult small_result =
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            small_change_cost,
            Eigen::Vector2d::Zero());

    const mpc::IncrementalLqrControlResult large_result =
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            large_change_cost,
            Eigen::Vector2d::Zero());

    EXPECT_LT(
        large_result.correction_change.norm(),
        small_result.correction_change.norm());
}

TEST(IncrementalLqrController, RejectsNonPositiveTimeStep)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    const mpc::State state =
        references.front().state;

    EXPECT_THROW(
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.0,
            makeIncrementalWeights(),
            Eigen::Vector2d::Zero()),
        std::invalid_argument);

    EXPECT_THROW(
        mpc::computeIncrementalLqrControl(
            state,
            references,
            -0.1,
            makeIncrementalWeights(),
            Eigen::Vector2d::Zero()),
        std::invalid_argument);
}

TEST(IncrementalLqrController, RejectsInsufficientReferences)
{
    const std::vector<mpc::Reference> references(1);

    const mpc::State state;

    EXPECT_THROW(
        mpc::computeIncrementalLqrControl(
            state,
            references,
            0.1,
            makeIncrementalWeights(),
            Eigen::Vector2d::Zero()),
        std::invalid_argument);
}

TEST(BoxMpcController, ZeroErrorReturnsReferenceInput)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    const mpc::State state =
        references.front().state;

    const mpc::BoxMpcControlResult result =
        mpc::computeBoxConstrainedMpcControl(
            state,
            references,
            0.1,
            makeWeights(),
            mpc::ControlLimits{},
            Eigen::VectorXd{});

    EXPECT_TRUE(
        result.qp_solution.converged);

    EXPECT_NEAR(
        result.error.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.correction.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        result.command.linear_velocity,
        references.front().input.linear_velocity,
        kTolerance);

    EXPECT_NEAR(
        result.command.angular_velocity,
        references.front().input.angular_velocity,
        kTolerance);

    EXPECT_EQ(
        result.qp_solution.decision.size(),
        40);
}

TEST(BoxMpcController, CommandRespectsInputLimits)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.y += 1.0;
    state.yaw += 0.5;

    const mpc::ControlLimits limits;

    const mpc::BoxMpcControlResult result =
        mpc::computeBoxConstrainedMpcControl(
            state,
            references,
            0.1,
            makeWeights(),
            limits,
            Eigen::VectorXd{});

    EXPECT_TRUE(
        result.qp_solution.converged);

    EXPECT_GE(
        result.command.linear_velocity,
        limits.minimum_linear_velocity -
            kTolerance);

    EXPECT_LE(
        result.command.linear_velocity,
        limits.maximum_linear_velocity +
            kTolerance);

    EXPECT_LE(
        std::abs(
            result.command.angular_velocity),
        limits.maximum_absolute_angular_velocity +
            kTolerance);

    EXPECT_TRUE(
        (result.qp_solution.decision.array() >=
         mpc::buildCorrectionBounds(
             references,
             references.size() - 1,
             limits).lower.array() -
             kTolerance).all());

    EXPECT_TRUE(
        (result.qp_solution.decision.array() <=
         mpc::buildCorrectionBounds(
             references,
             references.size() - 1,
             limits).upper.array() +
             kTolerance).all());
}

TEST(BoxMpcController, MatchesLqrWhenConstraintsAreInactive)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    mpc::State state =
        references.front().state;

    state.x += 0.01;
    state.y += 0.01;
    state.yaw += 0.01;

    mpc::ControlLimits wide_limits;
    wide_limits.minimum_linear_velocity = -10.0;
    wide_limits.maximum_linear_velocity = 10.0;
    wide_limits.maximum_absolute_angular_velocity = 10.0;

    mpc::BoxQpOptions options;
    options.maximum_iterations = 3000;
    options.tolerance = 1.0e-10;

    const mpc::LqrControlResult lqr =
        mpc::computeLqrControl(
            state,
            references,
            0.1,
            makeWeights());

    const mpc::BoxMpcControlResult mpc_result =
        mpc::computeBoxConstrainedMpcControl(
            state,
            references,
            0.1,
            makeWeights(),
            wide_limits,
            Eigen::VectorXd{},
            options);

    EXPECT_TRUE(
        mpc_result.qp_solution.converged);

    EXPECT_TRUE(
        mpc_result.correction.isApprox(
            lqr.correction,
            1.0e-7));

    EXPECT_NEAR(
        mpc_result.command.linear_velocity,
        lqr.command.linear_velocity,
        1.0e-7);

    EXPECT_NEAR(
        mpc_result.command.angular_velocity,
        lqr.command.angular_velocity,
        1.0e-7);
}

TEST(BoxMpcController, ShiftsPreviousDecisionForWarmStart)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    const Eigen::Index decision_dimension =
        2 *
        static_cast<Eigen::Index>(
            references.size() - 1);

    const Eigen::VectorXd previous_decision =
        Eigen::VectorXd::LinSpaced(
            decision_dimension,
            -0.04,
            0.04);

    const mpc::BoxMpcControlResult result =
        mpc::computeBoxConstrainedMpcControl(
            references.front().state,
            references,
            0.1,
            makeWeights(),
            mpc::ControlLimits{},
            previous_decision);

    const Eigen::VectorXd expected =
        mpc::shiftControlSequenceForWarmStart(
            previous_decision);

    EXPECT_TRUE(
        result.initial_guess.isApprox(
            expected,
            kTolerance));
}

TEST(BoxMpcController, RejectsWrongPreviousDecisionSize)
{
    const std::vector<mpc::Reference> references =
        makeReferences();

    EXPECT_THROW(
        mpc::computeBoxConstrainedMpcControl(
            references.front().state,
            references,
            0.1,
            makeWeights(),
            mpc::ControlLimits{},
            Eigen::Vector3d::Zero()),
        std::invalid_argument);
}
