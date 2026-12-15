// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/finite_horizon_lqr.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

mpc::LinearModel makeSimpleModel()
{
    mpc::LinearModel model;

    model.A.setIdentity();
    model.B.setZero();

    model.B(0, 0) = 1.0;
    model.B(2, 1) = 1.0;

    return model;
}

} // namespace

TEST(FiniteHorizonLqr, MatchesSingleStepHandCalculation)
{
    const mpc::LinearModel model =
        makeSimpleModel();

    const Eigen::Matrix3d state_cost =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d next_cost =
        Eigen::Matrix3d::Identity();

    const mpc::RiccatiResult result =
        mpc::riccatiStep(
            model,
            state_cost,
            input_cost,
            next_cost);

    mpc::FeedbackGain expected_gain;
    expected_gain <<
        0.5, 0.0, 0.0,
        0.0, 0.0, 0.5;

    Eigen::Matrix3d expected_cost =
        Eigen::Matrix3d::Zero();

    expected_cost.diagonal() <<
        1.5, 2.0, 1.5;

    EXPECT_TRUE(
        result.gain.isApprox(
            expected_gain,
            kTolerance));

    EXPECT_TRUE(
        result.cost_to_go.isApprox(
            expected_cost,
            kTolerance));
}

TEST(FiniteHorizonLqr, ZeroInputMatrixProducesZeroGain)
{
    mpc::LinearModel model;

    model.A.setIdentity();
    model.B.setZero();

    const mpc::RiccatiResult result =
        mpc::riccatiStep(
            model,
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            Eigen::Matrix3d::Identity());

    EXPECT_NEAR(
        result.gain.norm(),
        0.0,
        kTolerance);
}

TEST(FiniteHorizonLqr, LargerInputCostProducesSmallerGain)
{
    const mpc::LinearModel model =
        makeSimpleModel();

    const Eigen::Matrix3d state_cost =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix3d next_cost =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d small_input_cost =
        Eigen::Matrix2d::Identity();

    const Eigen::Matrix2d large_input_cost =
        100.0 * Eigen::Matrix2d::Identity();

    const mpc::RiccatiResult small_cost_result =
        mpc::riccatiStep(
            model,
            state_cost,
            small_input_cost,
            next_cost);

    const mpc::RiccatiResult large_cost_result =
        mpc::riccatiStep(
            model,
            state_cost,
            large_input_cost,
            next_cost);

    EXPECT_LT(
        large_cost_result.gain.norm(),
        small_cost_result.gain.norm());
}

TEST(FiniteHorizonLqr, CostToGoIsSymmetric)
{
    mpc::LinearModel model;

    model.A <<
        1.0, 0.2, 0.0,
        0.0, 1.0, 0.3,
        0.0, 0.0, 1.0;

    model.B <<
        0.1, 0.0,
        0.05, 0.02,
        0.0, 0.1;

    Eigen::Matrix3d state_cost =
        Eigen::Matrix3d::Zero();

    state_cost.diagonal() <<
        1.0, 2.0, 3.0;

    Eigen::Matrix2d input_cost =
        Eigen::Matrix2d::Zero();

    input_cost.diagonal() <<
        0.5, 0.8;

    Eigen::Matrix3d next_cost =
        Eigen::Matrix3d::Zero();

    next_cost.diagonal() <<
        4.0, 5.0, 6.0;

    const mpc::RiccatiResult result =
        mpc::riccatiStep(
            model,
            state_cost,
            input_cost,
            next_cost);

    EXPECT_TRUE(
        result.cost_to_go.isApprox(
            result.cost_to_go.transpose(),
            kTolerance));
}

TEST(FiniteHorizonLqr, FeedbackReducesControllableError)
{
    const mpc::LinearModel model =
        makeSimpleModel();

    const mpc::RiccatiResult result =
        mpc::riccatiStep(
            model,
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            Eigen::Matrix3d::Identity());

    Eigen::Vector3d error;
    error << 1.0, 0.0, 0.0;

    const Eigen::Vector2d correction =
        -result.gain * error;

    const Eigen::Vector3d next_error =
        model.A * error +
        model.B * correction;

    EXPECT_LT(
        next_error.norm(),
        error.norm());
}

TEST(FiniteHorizonLqr, ReturnsOneGainPerModel)
{
    const std::vector<mpc::LinearModel> models(
        3,
        makeSimpleModel());

    const mpc::FiniteHorizonLqrSolution solution =
        mpc::solveFiniteHorizonLqr(
            models,
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            Eigen::Matrix3d::Identity());

    EXPECT_EQ(solution.gains.size(), 3U);
    EXPECT_EQ(solution.costs_to_go.size(), 4U);
}

TEST(FiniteHorizonLqr, OneStepHorizonMatchesRiccatiStep)
{
    const mpc::LinearModel model =
        makeSimpleModel();

    const Eigen::Matrix3d state_cost =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d terminal_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const mpc::RiccatiResult expected =
        mpc::riccatiStep(
            model,
            state_cost,
            input_cost,
            terminal_cost);

    const std::vector<mpc::LinearModel> models{
        model
    };

    const mpc::FiniteHorizonLqrSolution solution =
        mpc::solveFiniteHorizonLqr(
            models,
            state_cost,
            input_cost,
            terminal_cost);

    ASSERT_EQ(solution.gains.size(), 1U);
    ASSERT_EQ(solution.costs_to_go.size(), 2U);

    EXPECT_TRUE(
        solution.gains[0].isApprox(
            expected.gain,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[0].isApprox(
            expected.cost_to_go,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[1].isApprox(
            terminal_cost,
            kTolerance));
}

TEST(FiniteHorizonLqr, MatchesTwoStepHandCalculation)
{
    const std::vector<mpc::LinearModel> models(
        2,
        makeSimpleModel());

    const mpc::FiniteHorizonLqrSolution solution =
        mpc::solveFiniteHorizonLqr(
            models,
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            Eigen::Matrix3d::Identity());

    ASSERT_EQ(solution.gains.size(), 2U);
    ASSERT_EQ(solution.costs_to_go.size(), 3U);

    mpc::FeedbackGain expected_first_gain;
    expected_first_gain <<
        0.6, 0.0, 0.0,
        0.0, 0.0, 0.6;

    mpc::FeedbackGain expected_last_gain;
    expected_last_gain <<
        0.5, 0.0, 0.0,
        0.0, 0.0, 0.5;

    Eigen::Matrix3d expected_first_cost =
        Eigen::Matrix3d::Zero();

    expected_first_cost.diagonal() <<
        1.6, 3.0, 1.6;

    Eigen::Matrix3d expected_second_cost =
        Eigen::Matrix3d::Zero();

    expected_second_cost.diagonal() <<
        1.5, 2.0, 1.5;

    EXPECT_TRUE(
        solution.gains[0].isApprox(
            expected_first_gain,
            kTolerance));

    EXPECT_TRUE(
        solution.gains[1].isApprox(
            expected_last_gain,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[0].isApprox(
            expected_first_cost,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[1].isApprox(
            expected_second_cost,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[2].isApprox(
            Eigen::Matrix3d::Identity(),
            kTolerance));
}

TEST(FiniteHorizonLqr, PreservesTimeVaryingModelOrder)
{
    mpc::LinearModel model_at_0 =
        makeSimpleModel();

    mpc::LinearModel model_at_1 =
        makeSimpleModel();

    // Make the two models deliberately different.
    model_at_0.A(0, 1) = 0.25;

    model_at_1.B(0, 0) = 0.25;
    model_at_1.B(2, 1) = 2.0;

    const Eigen::Matrix3d state_cost =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix2d input_cost =
        Eigen::Matrix2d::Identity();

    const Eigen::Matrix3d terminal_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const std::vector<mpc::LinearModel> models{
        model_at_0,
        model_at_1
    };

    // Backward recursion first calculates the last step.
    const mpc::RiccatiResult expected_step_1 =
        mpc::riccatiStep(
            model_at_1,
            state_cost,
            input_cost,
            terminal_cost);

    // Then it uses P1 to calculate the first step.
    const mpc::RiccatiResult expected_step_0 =
        mpc::riccatiStep(
            model_at_0,
            state_cost,
            input_cost,
            expected_step_1.cost_to_go);

    const mpc::FiniteHorizonLqrSolution solution =
        mpc::solveFiniteHorizonLqr(
            models,
            state_cost,
            input_cost,
            terminal_cost);

    ASSERT_EQ(solution.gains.size(), 2U);
    ASSERT_EQ(solution.costs_to_go.size(), 3U);

    EXPECT_TRUE(
        solution.gains[0].isApprox(
            expected_step_0.gain,
            kTolerance));

    EXPECT_TRUE(
        solution.gains[1].isApprox(
            expected_step_1.gain,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[0].isApprox(
            expected_step_0.cost_to_go,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[1].isApprox(
            expected_step_1.cost_to_go,
            kTolerance));

    EXPECT_TRUE(
        solution.costs_to_go[2].isApprox(
            terminal_cost,
            kTolerance));
}

TEST(FiniteHorizonLqr, EmptyHorizonContainsOnlyTerminalCost)
{
    const std::vector<mpc::LinearModel> models;

    Eigen::Matrix3d terminal_cost =
        2.0 * Eigen::Matrix3d::Identity();

    const mpc::FiniteHorizonLqrSolution solution =
        mpc::solveFiniteHorizonLqr(
            models,
            Eigen::Matrix3d::Identity(),
            Eigen::Matrix2d::Identity(),
            terminal_cost);

    EXPECT_TRUE(solution.gains.empty());
    ASSERT_EQ(solution.costs_to_go.size(), 1U);

    EXPECT_TRUE(
        solution.costs_to_go[0].isApprox(
            terminal_cost,
            kTolerance));
}