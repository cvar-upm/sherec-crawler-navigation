// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <vector>
#include <gtest/gtest.h>
#include <stdexcept>

#include "crawler_mpc_controller/core/condensed_qp.hpp"
#include "crawler_mpc_controller/core/finite_horizon_lqr.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

mpc::LinearModel makeFirstModel()
{
    mpc::LinearModel model;

    model.A <<
        1.0, 0.1, 0.0,
        0.0, 1.0, 0.2,
        0.0, 0.0, 1.0;

    model.B <<
        0.1, 0.0,
        0.0, 0.0,
        0.0, 0.1;

    return model;
}

mpc::LinearModel makeSecondModel()
{
    mpc::LinearModel model;

    model.A <<
        1.0, 0.2, 0.0,
        0.0, 1.0, 0.1,
        0.0, 0.0, 1.0;

    model.B <<
        0.1, 0.0,
        0.0, 0.0,
        0.0, 0.1;

    return model;
}

}  // namespace

TEST(CondensedPrediction, EmptyHorizonProducesEmptyMatrices)
{
    const std::vector<mpc::LinearModel> models;

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction(models);

    EXPECT_EQ(prediction.phi.rows(), 0);
    EXPECT_EQ(prediction.phi.cols(), 3);

    EXPECT_EQ(prediction.gamma.rows(), 0);
    EXPECT_EQ(prediction.gamma.cols(), 0);
}

TEST(CondensedPrediction, OneStepMatchesLinearModel)
{
    const mpc::LinearModel model =
        makeFirstModel();

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction({model});

    EXPECT_TRUE(
        prediction.phi.isApprox(
            model.A,
            kTolerance));

    EXPECT_TRUE(
        prediction.gamma.isApprox(
            model.B,
            kTolerance));
}

TEST(CondensedPrediction, MatchesTwoStepPropagation)
{
    const mpc::LinearModel first =
        makeFirstModel();

    const mpc::LinearModel second =
        makeSecondModel();

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction(
            {first, second});

    Eigen::Vector3d initial_error;
    initial_error <<
        0.05,
        0.10,
        0.20;

    Eigen::Vector2d first_input;
    first_input <<
        0.01,
        -0.02;

    Eigen::Vector2d second_input;
    second_input <<
        -0.03,
        0.04;

    Eigen::Vector4d stacked_inputs;
    stacked_inputs <<
        first_input,
        second_input;

    const Eigen::VectorXd condensed_errors =
        prediction.phi * initial_error +
        prediction.gamma * stacked_inputs;

    const Eigen::Vector3d first_error =
        first.A * initial_error +
        first.B * first_input;

    const Eigen::Vector3d second_error =
        second.A * first_error +
        second.B * second_input;

    EXPECT_TRUE(
        condensed_errors.segment<3>(0).isApprox(
            first_error,
            kTolerance));

    EXPECT_TRUE(
        condensed_errors.segment<3>(3).isApprox(
            second_error,
            kTolerance));
}

TEST(CondensedCost, OneStepMatchesAnalyticalFormula)
{
    const mpc::LinearModel model =
        makeFirstModel();

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction({model});

    Eigen::Vector3d initial_error;
    initial_error <<
        0.05,
        0.10,
        0.20;

    const Eigen::Matrix3d state_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        0.5 * Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d terminal_cost =
        3.0 * Eigen::Matrix3d::Identity();

    const mpc::CondensedCost cost =
        mpc::buildCondensedCost(
            prediction,
            initial_error,
            state_cost,
            input_cost,
            terminal_cost);

    const Eigen::Matrix2d expected_hessian =
        2.0 *
        (model.B.transpose() *
             terminal_cost *
             model.B +
         input_cost);

    const Eigen::Vector2d expected_gradient =
        2.0 *
        model.B.transpose() *
        terminal_cost *
        model.A *
        initial_error;

    EXPECT_TRUE(
        cost.hessian.isApprox(
            expected_hessian,
            kTolerance));

    EXPECT_TRUE(
        cost.gradient.isApprox(
            expected_gradient,
            kTolerance));
}

TEST(CondensedCost, MatchesTwoStepRolloutCost)
{
    const mpc::LinearModel first =
        makeFirstModel();

    const mpc::LinearModel second =
        makeSecondModel();

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction(
            {first, second});

    Eigen::Vector3d initial_error;
    initial_error <<
        0.05,
        0.10,
        0.20;

    Eigen::Vector2d first_input;
    first_input <<
        0.01,
        -0.02;

    Eigen::Vector2d second_input;
    second_input <<
        -0.03,
        0.04;

    Eigen::Vector4d stacked_inputs;
    stacked_inputs <<
        first_input,
        second_input;

    const Eigen::Matrix3d state_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        0.5 * Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d terminal_cost =
        3.0 * Eigen::Matrix3d::Identity();

    const mpc::CondensedCost cost =
        mpc::buildCondensedCost(
            prediction,
            initial_error,
            state_cost,
            input_cost,
            terminal_cost);

    const double condensed_value =
        0.5 *
            stacked_inputs.dot(
                cost.hessian *
                stacked_inputs) +
        cost.gradient.dot(
            stacked_inputs) +
        cost.constant;

    const Eigen::Vector3d first_error =
        first.A * initial_error +
        first.B * first_input;

    const Eigen::Vector3d second_error =
        second.A * first_error +
        second.B * second_input;

    const double rollout_value =
        initial_error.dot(
            state_cost *
            initial_error) +
        first_input.dot(
            input_cost *
            first_input) +
        first_error.dot(
            state_cost *
            first_error) +
        second_input.dot(
            input_cost *
            second_input) +
        second_error.dot(
            terminal_cost *
            second_error);

    EXPECT_NEAR(
        condensed_value,
        rollout_value,
        kTolerance);
}

TEST(CondensedCost, RejectsEmptyHorizon)
{
    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction({});

    EXPECT_THROW(
        mpc::buildCondensedCost(
            prediction,
            Eigen::Vector3d::Zero(),
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            Eigen::Matrix3d::Identity()),
        std::invalid_argument);
}

TEST(UnconstrainedQp, SolvesAnalyticalQuadratic)
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Zero();

    cost.hessian.diagonal() <<
        2.0,
        4.0;

    cost.gradient.resize(2);
    cost.gradient <<
        4.0,
        -8.0;

    cost.constant = 10.0;

    const mpc::UnconstrainedQpSolution solution =
        mpc::solveUnconstrainedQp(cost);

    Eigen::Vector2d expected;
    expected <<
        -2.0,
        2.0;

    EXPECT_TRUE(
        solution.decision.isApprox(
            expected,
            kTolerance));

    const Eigen::VectorXd gradient_at_solution =
        cost.hessian *
            solution.decision +
        cost.gradient;

    EXPECT_NEAR(
        gradient_at_solution.norm(),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        solution.objective,
        -2.0,
        kTolerance);
}

TEST(UnconstrainedQp, MatchesFiniteHorizonLqr)
{
    const std::vector<mpc::LinearModel> models{
        makeFirstModel(),
        makeSecondModel()};

    Eigen::Vector3d initial_error;
    initial_error <<
        0.05,
        0.10,
        0.20;

    const Eigen::Matrix3d state_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        0.5 * Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d terminal_cost =
        3.0 * Eigen::Matrix3d::Identity();

    const mpc::CondensedPrediction prediction =
        mpc::buildCondensedPrediction(
            models);

    const mpc::CondensedCost cost =
        mpc::buildCondensedCost(
            prediction,
            initial_error,
            state_cost,
            input_cost,
            terminal_cost);

    const mpc::UnconstrainedQpSolution qp_solution =
        mpc::solveUnconstrainedQp(
            cost);

    const mpc::FiniteHorizonLqrSolution lqr_solution =
        mpc::solveFiniteHorizonLqr(
            models,
            state_cost,
            input_cost,
            terminal_cost);

    Eigen::Vector3d error =
        initial_error;

    for (std::size_t k = 0;
         k < models.size();
         ++k) {
        const Eigen::Vector2d expected_input =
            -lqr_solution.gains[k] *
            error;

        const Eigen::Vector2d qp_input =
            qp_solution.decision.segment<2>(
                2 * static_cast<Eigen::Index>(k));

        EXPECT_TRUE(
            qp_input.isApprox(
                expected_input,
                1.0e-10));

        error =
            models[k].A * error +
            models[k].B * expected_input;
    }
}

TEST(UnconstrainedQp, RejectsNonPositiveHessian)
{
    mpc::CondensedCost cost;

    cost.hessian =
        -Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector2d::Zero();

    EXPECT_THROW(
        mpc::solveUnconstrainedQp(cost),
        std::runtime_error);
}

TEST(UnconstrainedQp, RejectsDimensionMismatch)
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector3d::Zero();

    EXPECT_THROW(
        mpc::solveUnconstrainedQp(cost),
        std::invalid_argument);
}

TEST(BoxConstraints, ConvertsAbsoluteLimitsToCorrections)
{
    std::vector<mpc::Reference> references(3);

    references[0].input.linear_velocity = 0.05;
    references[0].input.angular_velocity = 0.01;

    references[1].input.linear_velocity = -0.02;
    references[1].input.angular_velocity = -0.03;

    // 第三个参考点是终端参考，不对应新的控制量。
    references[2].input.linear_velocity = 0.08;

    const mpc::ControlLimits limits;

    const mpc::BoxConstraints constraints =
        mpc::buildCorrectionBounds(
            references,
            2,
            limits);

    Eigen::Vector4d expected_lower;
    expected_lower <<
        -0.13,
        -0.085,
        -0.06,
        -0.045;

    Eigen::Vector4d expected_upper;
    expected_upper <<
        0.03,
        0.065,
        0.10,
        0.105;

    EXPECT_TRUE(
        constraints.lower.isApprox(
            expected_lower,
            kTolerance));

    EXPECT_TRUE(
        constraints.upper.isApprox(
            expected_upper,
            kTolerance));
}

TEST(BoxConstraints, ProjectionClampsEachElement)
{
    mpc::BoxConstraints constraints;

    constraints.lower.resize(4);
    constraints.lower <<
        -1.0,
        -2.0,
        -3.0,
        -4.0;

    constraints.upper.resize(4);
    constraints.upper <<
        1.0,
        2.0,
        3.0,
        4.0;

    Eigen::Vector4d decision;
    decision <<
        -5.0,
        -1.0,
        2.0,
        8.0;

    const Eigen::VectorXd projected =
        mpc::projectOntoBox(
            decision,
            constraints);

    Eigen::Vector4d expected;
    expected <<
        -1.0,
        -1.0,
        2.0,
        4.0;

    EXPECT_TRUE(
        projected.isApprox(
            expected,
            kTolerance));
}

TEST(BoxConstraints, RejectsInsufficientReferences)
{
    const std::vector<mpc::Reference> references(1);

    EXPECT_THROW(
        mpc::buildCorrectionBounds(
            references,
            2,
            mpc::ControlLimits{}),
        std::invalid_argument);
}

TEST(BoxConstraints, RejectsInconsistentBounds)
{
    mpc::BoxConstraints constraints;

    constraints.lower =
        Eigen::Vector2d(
            1.0,
            -1.0);

    constraints.upper =
        Eigen::Vector2d(
            0.0,
            1.0);

    EXPECT_THROW(
        mpc::projectOntoBox(
            Eigen::Vector2d::Zero(),
            constraints),
        std::invalid_argument);
}

TEST(AccelerationLimits, ReachGrowsWithPredictionStep)
{
    std::vector<mpc::Reference> references(3);

    references[0].input.linear_velocity = 0.05;
    references[1].input.linear_velocity = 0.05;

    const mpc::BoxConstraints bounds =
        mpc::buildCorrectionBounds(
            references,
            2,
            mpc::ControlLimits{});

    mpc::Input previous_command;
    previous_command.linear_velocity = 0.02;

    mpc::AccelerationLimits limits;
    limits.maximum_linear_acceleration = 0.1;
    limits.maximum_angular_acceleration = 0.4;

    const mpc::BoxConstraints limited =
        mpc::applyAccelerationLimits(
            bounds,
            references,
            previous_command,
            limits,
            0.1);

    Eigen::Vector4d expected_lower;
    expected_lower <<
        -0.04,
        -0.04,
        -0.05,
        -0.075;

    Eigen::Vector4d expected_upper;
    expected_upper <<
        -0.02,
        0.04,
        -0.01,
        0.075;

    EXPECT_TRUE(
        limited.lower.isApprox(
            expected_lower,
            kTolerance));

    EXPECT_TRUE(
        limited.upper.isApprox(
            expected_upper,
            kTolerance));
}

TEST(AccelerationLimits, PullsPreviousCommandInsideLimits)
{
    const std::vector<mpc::Reference> references(2);

    mpc::ControlLimits rotation_limits;
    rotation_limits.minimum_linear_velocity = 0.0;
    rotation_limits.maximum_linear_velocity = 0.0;
    rotation_limits.maximum_absolute_angular_velocity = 0.18;

    const mpc::BoxConstraints bounds =
        mpc::buildCorrectionBounds(
            references,
            1,
            rotation_limits);

    mpc::Input previous_command;
    previous_command.linear_velocity = -0.03;

    const mpc::BoxConstraints limited =
        mpc::applyAccelerationLimits(
            bounds,
            references,
            previous_command,
            mpc::AccelerationLimits{},
            0.1);

    EXPECT_NEAR(limited.lower(0), 0.0, kTolerance);
    EXPECT_NEAR(limited.upper(0), 0.0, kTolerance);

    EXPECT_NEAR(limited.lower(1), -0.04, kTolerance);
    EXPECT_NEAR(limited.upper(1), 0.04, kTolerance);
}

TEST(AccelerationLimits, RejectsNonPositiveAcceleration)
{
    const std::vector<mpc::Reference> references(2);

    const mpc::BoxConstraints bounds =
        mpc::buildCorrectionBounds(
            references,
            1,
            mpc::ControlLimits{});

    mpc::AccelerationLimits limits;
    limits.maximum_linear_acceleration = 0.0;

    EXPECT_THROW(
        mpc::applyAccelerationLimits(
            bounds,
            references,
            mpc::Input{},
            limits,
            0.1),
        std::invalid_argument);
}
