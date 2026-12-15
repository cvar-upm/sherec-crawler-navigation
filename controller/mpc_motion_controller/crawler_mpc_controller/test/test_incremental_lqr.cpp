// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/incremental_lqr.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

mpc::IncrementalLinearModel makeSimpleIncrementalModel()
{
    mpc::IncrementalLinearModel model;

    model.A.setIdentity();
    model.B.setZero();

    model.B(3, 0) = 1.0;
    model.B(4, 1) = 1.0;

    return model;
}

} // namespace

TEST(IncrementalLqr, BuildsAugmentedStateCost)
{
    Eigen::Matrix3d error_cost =
        Eigen::Matrix3d::Zero();

    error_cost.diagonal() <<
        1.0, 20.0, 5.0;

    Eigen::Matrix2d correction_cost =
        Eigen::Matrix2d::Zero();

    correction_cost.diagonal() <<
        0.1, 0.2;

    const mpc::AugmentedStateMatrix augmented =
        mpc::makeAugmentedStateCost(
            error_cost,
            correction_cost);

    EXPECT_TRUE((
        augmented.block<3, 3>(0, 0).isApprox(
            error_cost,
            kTolerance)));

    EXPECT_TRUE((
        augmented.block<2, 2>(3, 3).isApprox(
            correction_cost,
            kTolerance)));

    EXPECT_TRUE((
        augmented.block<3, 2>(0, 3).isApprox(
            Eigen::Matrix<double, 3, 2>::Zero(),
            kTolerance)));

    EXPECT_TRUE((
        augmented.block<2, 3>(3, 0).isApprox(
            Eigen::Matrix<double, 2, 3>::Zero(),
            kTolerance)));
}

TEST(IncrementalLqr, MatchesSingleStepHandCalculation)
{
    const mpc::IncrementalLinearModel model =
        makeSimpleIncrementalModel();

    const mpc::AugmentedStateMatrix state_cost =
        mpc::AugmentedStateMatrix::Identity();

    const Eigen::Matrix2d change_cost =
        Eigen::Matrix2d::Identity();

    const mpc::AugmentedStateMatrix next_cost =
        mpc::AugmentedStateMatrix::Identity();

    const mpc::IncrementalRiccatiResult result =
        mpc::incrementalRiccatiStep(
            model,
            state_cost,
            change_cost,
            next_cost);

    mpc::IncrementalFeedbackGain expected_gain =
        mpc::IncrementalFeedbackGain::Zero();

    expected_gain(0, 3) = 0.5;
    expected_gain(1, 4) = 0.5;

    mpc::AugmentedStateMatrix expected_cost =
        mpc::AugmentedStateMatrix::Zero();

    expected_cost.diagonal() <<
        2.0, 2.0, 2.0, 1.5, 1.5;

    EXPECT_TRUE(
        result.gain.isApprox(
            expected_gain,
            kTolerance));

    EXPECT_TRUE(
        result.cost_to_go.isApprox(
            expected_cost,
            kTolerance));
}

TEST(IncrementalLqr, LargerChangeCostProducesSmallerGain)
{
    const mpc::IncrementalLinearModel model =
        makeSimpleIncrementalModel();

    const mpc::AugmentedStateMatrix state_cost =
        mpc::AugmentedStateMatrix::Identity();

    const mpc::AugmentedStateMatrix next_cost =
        mpc::AugmentedStateMatrix::Identity();

    const mpc::IncrementalRiccatiResult small_cost =
        mpc::incrementalRiccatiStep(
            model,
            state_cost,
            Eigen::Matrix2d::Identity(),
            next_cost);

    const mpc::IncrementalRiccatiResult large_cost =
        mpc::incrementalRiccatiStep(
            model,
            state_cost,
            100.0 * Eigen::Matrix2d::Identity(),
            next_cost);

    EXPECT_LT(
        large_cost.gain.norm(),
        small_cost.gain.norm());
}

TEST(IncrementalLqr, MatchesTwoStepHandCalculation)
{
    const std::vector<mpc::IncrementalLinearModel> models(
        2,
        makeSimpleIncrementalModel());

    const mpc::IncrementalLqrSolution solution =
        mpc::solveIncrementalFiniteHorizonLqr(
            models,
            mpc::AugmentedStateMatrix::Identity(),
            Eigen::Matrix2d::Identity(),
            mpc::AugmentedStateMatrix::Identity());

    ASSERT_EQ(solution.gains.size(), 2U);
    ASSERT_EQ(solution.costs_to_go.size(), 3U);

    EXPECT_NEAR(
        solution.gains[0](0, 3),
        0.6,
        kTolerance);

    EXPECT_NEAR(
        solution.gains[0](1, 4),
        0.6,
        kTolerance);

    EXPECT_NEAR(
        solution.gains[1](0, 3),
        0.5,
        kTolerance);

    EXPECT_NEAR(
        solution.gains[1](1, 4),
        0.5,
        kTolerance);

    EXPECT_NEAR(
        solution.costs_to_go[0](3, 3),
        1.6,
        kTolerance);

    EXPECT_NEAR(
        solution.costs_to_go[0](4, 4),
        1.6,
        kTolerance);
}

TEST(IncrementalLqr, EmptyHorizonContainsOnlyTerminalCost)
{
    const std::vector<mpc::IncrementalLinearModel> models;

    const mpc::AugmentedStateMatrix terminal_cost =
        2.0 * mpc::AugmentedStateMatrix::Identity();

    const mpc::IncrementalLqrSolution solution =
        mpc::solveIncrementalFiniteHorizonLqr(
            models,
            mpc::AugmentedStateMatrix::Identity(),
            Eigen::Matrix2d::Identity(),
            terminal_cost);

    EXPECT_TRUE(solution.gains.empty());
    ASSERT_EQ(solution.costs_to_go.size(), 1U);

    EXPECT_TRUE(
        solution.costs_to_go[0].isApprox(
            terminal_cost,
            kTolerance));
}

TEST(IncrementalLqr, CostToGoRemainsSymmetric)
{
    const mpc::IncrementalLinearModel model =
        makeSimpleIncrementalModel();

    const mpc::IncrementalRiccatiResult result =
        mpc::incrementalRiccatiStep(
            model,
            mpc::AugmentedStateMatrix::Identity(),
            Eigen::Matrix2d::Identity(),
            2.0 * mpc::AugmentedStateMatrix::Identity());

    EXPECT_TRUE(
        result.cost_to_go.isApprox(
            result.cost_to_go.transpose(),
            kTolerance));
}

TEST(IncrementalLqr, RejectsNonPositiveControlCost)
{
    const mpc::IncrementalLinearModel model =
        makeSimpleIncrementalModel();

    const Eigen::Matrix2d invalid_change_cost =
        -2.0 * Eigen::Matrix2d::Identity();

    EXPECT_THROW(
        mpc::incrementalRiccatiStep(
            model,
            mpc::AugmentedStateMatrix::Identity(),
            invalid_change_cost,
            mpc::AugmentedStateMatrix::Identity()),
        std::runtime_error);
}
