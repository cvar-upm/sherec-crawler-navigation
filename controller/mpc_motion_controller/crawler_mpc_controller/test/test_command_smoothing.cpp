// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <gtest/gtest.h>
#include <vector>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/incremental_lqr.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/reference.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

constexpr double kDt = 0.1;
constexpr std::size_t kHorizonSteps = 20;
constexpr std::size_t kSimulationSteps = 1000;
constexpr double kReferenceVelocity = 0.08;

constexpr double kSettledLateralError = 0.02;
constexpr double kSettledYawError = 0.01;

constexpr std::size_t kNotSettled = kSimulationSteps + 1;

struct ClosedLoopMetrics
{
    double total_linear_change{0.0};
    double total_angular_change{0.0};

    double linear_change_energy{0.0};
    double angular_change_energy{0.0};

    double maximum_linear_step{0.0};
    double maximum_angular_step{0.0};

    mpc::ErrorState final_error{};

    std::size_t settling_step{kNotSettled};
};

void recordCommandChange(
    const mpc::Input& current,
    const mpc::Input& previous,
    ClosedLoopMetrics& metrics)
{
    const double linear_change =
        std::abs(
            current.linear_velocity -
            previous.linear_velocity);

    const double angular_change =
        std::abs(
            current.angular_velocity -
            previous.angular_velocity);

    metrics.total_linear_change +=
        linear_change;

    metrics.total_angular_change +=
        angular_change;

    metrics.linear_change_energy +=
        linear_change * linear_change;

    metrics.angular_change_energy +=
        angular_change * angular_change;

    metrics.maximum_linear_step =
        std::max(
            metrics.maximum_linear_step,
            linear_change);

    metrics.maximum_angular_step =
        std::max(
            metrics.maximum_angular_step,
            angular_change);
}

void updateSettlingStep(
    const mpc::ErrorState& error,
    const std::size_t completed_steps,
    ClosedLoopMetrics& metrics)
{
    const bool is_settled =
        std::abs(error.lateral) <
            kSettledLateralError &&
        std::abs(error.yaw) <
            kSettledYawError;

    if (!is_settled) {
        // 如果后来又离开误差范围，之前的稳定时间不算。
        metrics.settling_step =
            kNotSettled;

        return;
    }

    if (metrics.settling_step ==
        kNotSettled) {
        metrics.settling_step =
            completed_steps;
    }
}

mpc::LqrWeights makeStandardLqrWeights()
{
    mpc::LqrWeights weights;

    weights.state_cost.setZero();
    weights.state_cost.diagonal() <<
        1.0,
        20.0,
        5.0;

    weights.input_cost.setZero();
    weights.input_cost.diagonal() <<
        0.1,
        0.1;

    weights.terminal_cost =
        weights.state_cost;

    return weights;
}

mpc::IncrementalLqrWeights makeIncrementalLqrWeights(
    const double change_cost)
{
    mpc::IncrementalLqrWeights weights;

    weights.error_cost.setZero();
    weights.error_cost.diagonal() <<
        1.0,
        20.0,
        5.0;

    weights.correction_cost.setZero();
    weights.correction_cost.diagonal() <<
        0.1,
        0.1;

    weights.change_cost =
        change_cost *
        Eigen::Matrix2d::Identity();

    weights.terminal_cost =
        mpc::makeAugmentedStateCost(
            weights.error_cost,
            weights.correction_cost);

    return weights;
}

ClosedLoopMetrics runStandardLqrExperiment()
{
    mpc::State path_start;
    path_start.x = 0.0;
    path_start.y = 0.0;

    mpc::State path_goal;
    path_goal.x = 10.0;
    path_goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(
            path_start,
            path_goal);

    mpc::State state;
    state.x = 0.0;
    state.y = 0.10;
    state.yaw = 0.10;

    double progress = 0.0;

    mpc::Input previous_safe_command;

    const mpc::LqrWeights weights =
        makeStandardLqrWeights();

    const mpc::ControlLimits limits;

    ClosedLoopMetrics metrics;

    for (std::size_t step = 0;
         step < kSimulationSteps;
         ++step) {
        progress =
            mpc::updateProgress(
                path,
                state,
                progress);

        const std::vector<mpc::Reference> references =
            mpc::generateReferenceHorizon(
                path,
                progress,
                kReferenceVelocity,
                kDt,
                kHorizonSteps);

        const mpc::LqrControlResult result =
            mpc::computeLqrControl(
                state,
                references,
                kDt,
                weights);

        const mpc::Input safe_command =
            mpc::clampInput(
                result.command,
                limits);

        recordCommandChange(
            safe_command,
            previous_safe_command,
            metrics);

        previous_safe_command =
            safe_command;

        state =
            mpc::propagate(
                state,
                safe_command,
                kDt);

        const double post_step_progress =
            mpc::updateProgress(
                path,
                state,
                progress);

        const mpc::Reference post_step_reference =
            mpc::referenceAt(
                path,
                post_step_progress,
                kReferenceVelocity);

        const mpc::ErrorState post_step_error =
            mpc::trackingError(
                state,
                post_step_reference);

        updateSettlingStep(
            post_step_error,
            step + 1,
            metrics);
    }

    progress =
        mpc::updateProgress(
            path,
            state,
            progress);

    const mpc::Reference final_reference =
        mpc::referenceAt(
            path,
            progress,
            kReferenceVelocity);

    metrics.final_error =
        mpc::trackingError(
            state,
            final_reference);

    return metrics;
}

ClosedLoopMetrics runIncrementalLqrExperiment(
    const double change_cost)
{
    mpc::State path_start;
    path_start.x = 0.0;
    path_start.y = 0.0;

    mpc::State path_goal;
    path_goal.x = 10.0;
    path_goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(
            path_start,
            path_goal);

    mpc::State state;
    state.x = 0.0;
    state.y = 0.10;
    state.yaw = 0.10;

    double progress = 0.0;

    mpc::Input previous_safe_command;

    const mpc::IncrementalLqrWeights weights =
        makeIncrementalLqrWeights(
            change_cost);

    const mpc::ControlLimits limits;

    ClosedLoopMetrics metrics;

    for (std::size_t step = 0;
         step < kSimulationSteps;
         ++step) {
        progress =
            mpc::updateProgress(
                path,
                state,
                progress);

        const std::vector<mpc::Reference> references =
            mpc::generateReferenceHorizon(
                path,
                progress,
                kReferenceVelocity,
                kDt,
                kHorizonSteps);

        Eigen::Vector2d previous_correction;

        previous_correction <<
            previous_safe_command.linear_velocity -
                references.front().input.linear_velocity,
            previous_safe_command.angular_velocity -
                references.front().input.angular_velocity;

        const mpc::IncrementalLqrControlResult result =
            mpc::computeIncrementalLqrControl(
                state,
                references,
                kDt,
                weights,
                previous_correction);

        const mpc::Input safe_command =
            mpc::clampInput(
                result.command,
                limits);

        recordCommandChange(
            safe_command,
            previous_safe_command,
            metrics);

        previous_safe_command =
            safe_command;

        state =
            mpc::propagate(
                state,
                safe_command,
                kDt);

        const double post_step_progress =
            mpc::updateProgress(
                path,
                state,
                progress);

        const mpc::Reference post_step_reference =
            mpc::referenceAt(
                path,
                post_step_progress,
                kReferenceVelocity);

        const mpc::ErrorState post_step_error =
            mpc::trackingError(
                state,
                post_step_reference);

        updateSettlingStep(
            post_step_error,
            step + 1,
            metrics);
    }

    progress =
        mpc::updateProgress(
            path,
            state,
            progress);

    const mpc::Reference final_reference =
        mpc::referenceAt(
            path,
            progress,
            kReferenceVelocity);

    metrics.final_error =
        mpc::trackingError(
            state,
            final_reference);

    return metrics;
}

}  // namespace

TEST(CommandChangeMetrics, AccumulatesAppliedCommandChanges)
{
    ClosedLoopMetrics metrics;

    mpc::Input previous;

    mpc::Input first;
    first.linear_velocity = 0.02;
    first.angular_velocity = -0.03;

    mpc::Input second;
    second.linear_velocity = 0.05;
    second.angular_velocity = 0.01;

    recordCommandChange(
        first,
        previous,
        metrics);

    recordCommandChange(
        second,
        first,
        metrics);

    EXPECT_NEAR(
        metrics.total_linear_change,
        0.05,
        kTolerance);

    EXPECT_NEAR(
        metrics.total_angular_change,
        0.07,
        kTolerance);

    EXPECT_NEAR(
        metrics.linear_change_energy,
        0.02 * 0.02 + 0.03 * 0.03,
        kTolerance);

    EXPECT_NEAR(
        metrics.angular_change_energy,
        0.03 * 0.03 + 0.04 * 0.04,
        kTolerance);

    EXPECT_NEAR(
        metrics.maximum_linear_step,
        0.03,
        kTolerance);

    EXPECT_NEAR(
        metrics.maximum_angular_step,
        0.04,
        kTolerance);
}

TEST(CommandSmoothing, StandardLqrBaselineConverges)
{
    const ClosedLoopMetrics metrics =
        runStandardLqrExperiment();

    EXPECT_TRUE(
        std::isfinite(
            metrics.linear_change_energy));

    EXPECT_TRUE(
        std::isfinite(
            metrics.angular_change_energy));

    EXPECT_GT(
        metrics.linear_change_energy,
        0.0);

    EXPECT_GT(
        metrics.angular_change_energy,
        0.0);

    EXPECT_GT(
        metrics.maximum_linear_step,
        0.0);

    EXPECT_GT(
        metrics.maximum_angular_step,
        0.0);

    EXPECT_LT(
        std::abs(metrics.final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(metrics.final_error.yaw),
        0.01);
}

TEST(CommandSmoothing, IncrementalLqrExperimentConverges)
{
    const ClosedLoopMetrics metrics =
        runIncrementalLqrExperiment(1.0);

    EXPECT_TRUE(
        std::isfinite(
            metrics.linear_change_energy));

    EXPECT_TRUE(
        std::isfinite(
            metrics.angular_change_energy));

    EXPECT_GT(
        metrics.linear_change_energy,
        0.0);

    EXPECT_GT(
        metrics.angular_change_energy,
        0.0);

    EXPECT_GT(
        metrics.maximum_linear_step,
        0.0);

    EXPECT_GT(
        metrics.maximum_angular_step,
        0.0);

    EXPECT_LT(
        std::abs(metrics.final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(metrics.final_error.yaw),
        0.01);
}

TEST(
    CommandSmoothing,
    IncrementalLqrReducesCommandChangeEnergy)
{
    const ClosedLoopMetrics standard =
        runStandardLqrExperiment();

    const ClosedLoopMetrics incremental =
        runIncrementalLqrExperiment(1.0);

    EXPECT_LT(
        incremental.linear_change_energy,
        standard.linear_change_energy);

    EXPECT_LT(
        incremental.angular_change_energy,
        standard.angular_change_energy);

    EXPECT_LT(
        incremental.maximum_linear_step,
        standard.maximum_linear_step);

    EXPECT_LT(
        standard.settling_step,
        kNotSettled);

    EXPECT_LT(
        incremental.settling_step,
        kNotSettled);
}

TEST(
    CommandSmoothing,
    LargerChangeCostTradesSpeedForSmoothness)
{
    const ClosedLoopMetrics nominal =
        runIncrementalLqrExperiment(1.0);

    const ClosedLoopMetrics strongly_smoothed =
        runIncrementalLqrExperiment(100.0);

    EXPECT_LT(
        strongly_smoothed.linear_change_energy,
        nominal.linear_change_energy);

    EXPECT_LT(
        strongly_smoothed.angular_change_energy,
        nominal.angular_change_energy);

    EXPECT_LT(
        strongly_smoothed.maximum_linear_step,
        nominal.maximum_linear_step);

    EXPECT_LT(
        strongly_smoothed.maximum_angular_step,
        nominal.maximum_angular_step);

    EXPECT_LT(
        nominal.settling_step,
        kNotSettled);

    EXPECT_LT(
        strongly_smoothed.settling_step,
        kNotSettled);

    EXPECT_GT(
        strongly_smoothed.settling_step,
        nominal.settling_step);

    EXPECT_LT(
        std::abs(
            strongly_smoothed.final_error.lateral),
        kSettledLateralError);

    EXPECT_LT(
        std::abs(
            strongly_smoothed.final_error.yaw),
        kSettledYawError);
}
