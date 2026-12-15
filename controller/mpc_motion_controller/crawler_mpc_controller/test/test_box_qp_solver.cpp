// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/box_qp_solver.hpp"
#include "crawler_mpc_controller/core/condensed_qp.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-8;

mpc::BoxConstraints makeWideBounds()
{
    mpc::BoxConstraints constraints;

    constraints.lower =
        Eigen::Vector2d::Constant(-10.0);

    constraints.upper =
        Eigen::Vector2d::Constant(10.0);

    return constraints;
}

mpc::CondensedCost makeIllConditionedCost()
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Zero();

    cost.hessian.diagonal() <<
        1.0,
        100.0;

    cost.gradient =
        Eigen::Vector2d(
            -1.0,
            -100.0);

    return cost;
}

}  // namespace

TEST(ProjectedGradientQp, MatchesUnconstrainedSolutionInsideBox)
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Zero();

    cost.hessian.diagonal() <<
        2.0,
        4.0;

    cost.gradient =
        Eigen::Vector2d(
            -2.0,
            4.0);

    const mpc::UnconstrainedQpSolution unconstrained =
        mpc::solveUnconstrainedQp(cost);

    const mpc::BoxQpSolution constrained =
        mpc::solveProjectedGradientQp(
            cost,
            makeWideBounds(),
            Eigen::Vector2d::Zero());

    EXPECT_TRUE(constrained.converged);

    EXPECT_TRUE(
        constrained.decision.isApprox(
            unconstrained.decision,
            kTolerance));

    EXPECT_LT(
        constrained.projected_gradient_norm,
        1.0e-8);
}

TEST(ProjectedGradientQp, FindsBoundaryOptimum)
{
    mpc::CondensedCost cost;

    cost.hessian =
        2.0 * Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector2d(
            -6.0,
            6.0);

    mpc::BoxConstraints constraints;

    constraints.lower =
        Eigen::Vector2d::Constant(-1.0);

    constraints.upper =
        Eigen::Vector2d::Constant(1.0);

    const mpc::BoxQpSolution solution =
        mpc::solveProjectedGradientQp(
            cost,
            constraints,
            Eigen::Vector2d::Zero());

    Eigen::Vector2d expected;
    expected <<
        1.0,
        -1.0;

    EXPECT_TRUE(solution.converged);

    EXPECT_TRUE(
        solution.decision.isApprox(
            expected,
            kTolerance));

    EXPECT_TRUE(
        (solution.decision.array() >=
         constraints.lower.array()).all());

    EXPECT_TRUE(
        (solution.decision.array() <=
         constraints.upper.array()).all());
}

TEST(ProjectedGradientQp, RejectsDimensionMismatch)
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector2d::Zero();

    EXPECT_THROW(
        mpc::solveProjectedGradientQp(
            cost,
            makeWideBounds(),
            Eigen::Vector3d::Zero()),
        std::invalid_argument);
}

TEST(ProjectedGradientQp, RejectsZeroIterations)
{
    mpc::CondensedCost cost;

    cost.hessian =
        Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector2d::Zero();

    mpc::ProjectedGradientOptions options;
    options.maximum_iterations = 0;

    EXPECT_THROW(
        mpc::solveProjectedGradientQp(
            cost,
            makeWideBounds(),
            Eigen::Vector2d::Zero(),
            options),
        std::invalid_argument);
}

TEST(FistaQp, MatchesProjectedGradientWithFewerIterations)
{
    const mpc::CondensedCost cost =
        makeIllConditionedCost();

    const mpc::BoxConstraints constraints =
        makeWideBounds();

    mpc::BoxQpOptions options;
    options.maximum_iterations = 3000;
    options.tolerance = 1.0e-8;

    const mpc::BoxQpSolution projected_gradient =
        mpc::solveProjectedGradientQp(
            cost,
            constraints,
            Eigen::Vector2d::Zero(),
            options);

    const mpc::BoxQpSolution fista =
        mpc::solveFistaQp(
            cost,
            constraints,
            Eigen::Vector2d::Zero(),
            options);

    EXPECT_TRUE(projected_gradient.converged);
    EXPECT_TRUE(fista.converged);

    EXPECT_TRUE(
        fista.decision.isApprox(
            projected_gradient.decision,
            1.0e-6));

    EXPECT_LT(
        fista.projected_gradient_norm,
        options.tolerance);

    EXPECT_LT(
        fista.iterations,
        projected_gradient.iterations);
}

TEST(FistaQp, FindsBoundaryOptimum)
{
    mpc::CondensedCost cost;

    cost.hessian =
        2.0 * Eigen::Matrix2d::Identity();

    cost.gradient =
        Eigen::Vector2d(
            -6.0,
            6.0);

    mpc::BoxConstraints constraints;

    constraints.lower =
        Eigen::Vector2d::Constant(-1.0);

    constraints.upper =
        Eigen::Vector2d::Constant(1.0);

    const mpc::BoxQpSolution solution =
        mpc::solveFistaQp(
            cost,
            constraints,
            Eigen::Vector2d::Zero());

    Eigen::Vector2d expected;
    expected <<
        1.0,
        -1.0;

    EXPECT_TRUE(solution.converged);

    EXPECT_TRUE(
        solution.decision.isApprox(
            expected,
            kTolerance));

    EXPECT_TRUE(
        (solution.decision.array() >=
         constraints.lower.array()).all());

    EXPECT_TRUE(
        (solution.decision.array() <=
         constraints.upper.array()).all());
}

TEST(WarmStart, ShiftsControlSequenceForward)
{
    Eigen::VectorXd previous(6);

    previous <<
        0.1, 0.2,
        0.3, 0.4,
        0.5, 0.6;

    const Eigen::VectorXd shifted =
        mpc::shiftControlSequenceForWarmStart(
            previous);

    Eigen::VectorXd expected(6);

    expected <<
        0.3, 0.4,
        0.5, 0.6,
        0.5, 0.6;

    EXPECT_TRUE(
        shifted.isApprox(
            expected,
            kTolerance));
}

TEST(WarmStart, KeepsSingleControlInput)
{
    Eigen::Vector2d previous;
    previous <<
        0.05,
        -0.02;

    const Eigen::VectorXd shifted =
        mpc::shiftControlSequenceForWarmStart(
            previous);

    EXPECT_TRUE(
        shifted.isApprox(
            previous,
            kTolerance));
}

TEST(WarmStart, RejectsEmptySequence)
{
    EXPECT_THROW(
        mpc::shiftControlSequenceForWarmStart(
            Eigen::VectorXd{}),
        std::invalid_argument);
}

TEST(WarmStart, RejectsOddSequenceSize)
{
    EXPECT_THROW(
        mpc::shiftControlSequenceForWarmStart(
            Eigen::Vector3d::Zero()),
        std::invalid_argument);
}
