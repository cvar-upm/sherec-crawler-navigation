// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <vector>
#include <algorithm>
#include <string>
#include <chrono>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/reference.hpp"
#include "crawler_mpc_controller/core/incremental_lqr.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;
constexpr double kDt = 0.1;
constexpr std::size_t kHorizonSteps = 20;
constexpr std::size_t kSimulationSteps = 500;
constexpr double kReferenceVelocity = 0.08;

mpc::LqrWeights makeClosedLoopWeights()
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

mpc::IncrementalLqrWeights makeIncrementalClosedLoopWeights()
{
    mpc::IncrementalLqrWeights weights;

    weights.error_cost.setZero();
    weights.error_cost.diagonal() << 1.0, 20.0, 5.0;

    weights.correction_cost.setZero();
    weights.correction_cost.diagonal() << 0.1, 0.1;

    weights.change_cost.setZero();
    weights.change_cost.diagonal() << 1.0, 1.0;

    weights.terminal_cost =
        mpc::makeAugmentedStateCost(
            weights.error_cost,
            weights.correction_cost);

    return weights;
}

struct BoxMpcClosedLoopMetrics
{
    mpc::State final_state{};
    mpc::ErrorState final_error{};

    std::size_t total_iterations{0};
    std::size_t maximum_iterations{0};

    double maximum_projected_gradient_norm{0.0};

    std::chrono::nanoseconds total_compute_time{0};

    bool all_solves_converged{true};
    bool all_commands_within_limits{true};
};

BoxMpcClosedLoopMetrics runBoxMpcClosedLoop(
    const bool use_warm_start)
{
    mpc::State path_start;

    mpc::State path_goal;
    path_goal.x = 10.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(
            path_start,
            path_goal);

    mpc::State state;
    state.y = 0.10;
    state.yaw = 0.10;

    double progress = 0.0;

    const mpc::LqrWeights weights =
        makeClosedLoopWeights();

    const mpc::ControlLimits limits;

    mpc::BoxQpOptions options;
    options.maximum_iterations = 1000;
    options.tolerance = 1.0e-8;

    Eigen::VectorXd previous_decision;

    BoxMpcClosedLoopMetrics metrics;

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

        const auto start_time =
            std::chrono::steady_clock::now();

        const mpc::BoxMpcControlResult result =
            mpc::computeBoxConstrainedMpcControl(
                state,
                references,
                kDt,
                weights,
                limits,
                previous_decision,
                options);

        const auto end_time =
            std::chrono::steady_clock::now();

        metrics.total_compute_time +=
            std::chrono::duration_cast<
                std::chrono::nanoseconds>(
                    end_time - start_time);

        metrics.all_solves_converged =
            metrics.all_solves_converged &&
            result.qp_solution.converged;

        metrics.total_iterations +=
            result.qp_solution.iterations;

        metrics.maximum_iterations =
            std::max(
                metrics.maximum_iterations,
                result.qp_solution.iterations);

        metrics.maximum_projected_gradient_norm =
            std::max(
                metrics.maximum_projected_gradient_norm,
                result.qp_solution.projected_gradient_norm);

        const bool command_is_valid =
            result.command.linear_velocity >=
                limits.minimum_linear_velocity -
                    kTolerance &&
            result.command.linear_velocity <=
                limits.maximum_linear_velocity +
                    kTolerance &&
            std::abs(result.command.angular_velocity) <=
                limits.maximum_absolute_angular_velocity +
                    kTolerance;

        metrics.all_commands_within_limits =
            metrics.all_commands_within_limits &&
            command_is_valid;

        state =
            mpc::propagate(
                state,
                result.command,
                kDt);

        if (use_warm_start) {
            previous_decision =
                result.qp_solution.decision;
        } else {
            previous_decision.resize(0);
        }
    }

    progress =
        mpc::updateProgress(
            path,
            state,
            progress);

    metrics.final_state = state;

    metrics.final_error =
        mpc::trackingError(
            state,
            mpc::referenceAt(
                path,
                progress,
                kReferenceVelocity));

    return metrics;
}

} // namespace

TEST(ClosedLoop, ConvergesToStraightPathWithinLimits)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    mpc::State state;
    state.x = 0.0;
    state.y = 0.10;
    state.yaw = 0.10;

    double progress = 0.0;

    const mpc::LqrWeights weights =
        makeClosedLoopWeights();

    const mpc::ControlLimits limits;

    const mpc::ErrorState initial_error =
        mpc::trackingError(
            state,
            mpc::referenceAt(
                path,
                progress,
                kReferenceVelocity));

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

        const mpc::LqrControlResult control =
            mpc::computeLqrControl(
                state,
                references,
                kDt,
                weights);

        const mpc::Input safe_command =
            mpc::clampInput(
                control.command,
                limits);

        ASSERT_GE(
            safe_command.linear_velocity,
            limits.minimum_linear_velocity -
                kTolerance);

        ASSERT_LE(
            safe_command.linear_velocity,
            limits.maximum_linear_velocity +
                kTolerance);

        ASSERT_LE(
            std::abs(safe_command.angular_velocity),
            limits.maximum_absolute_angular_velocity +
                kTolerance);

        state =
            mpc::propagate(
                state,
                safe_command,
                kDt);
    }

    // Include the motion performed during the final iteration.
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

    const mpc::ErrorState final_error =
        mpc::trackingError(
            state,
            final_reference);

    EXPECT_LT(
        std::abs(final_error.lateral),
        std::abs(initial_error.lateral));

    EXPECT_LT(
        std::abs(final_error.yaw),
        std::abs(initial_error.yaw));

    EXPECT_LT(
        std::abs(final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(final_error.yaw),
        0.01);
}

TEST(ClosedLoop, IncrementalLqrConvergesWithinLimits)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(
            start,
            goal);

    mpc::State state;
    state.x = 0.0;
    state.y = 0.10;
    state.yaw = 0.10;

    double progress = 0.0;

    Eigen::Vector2d previous_correction =
        Eigen::Vector2d::Zero();

    const mpc::IncrementalLqrWeights weights =
        makeIncrementalClosedLoopWeights();

    const mpc::ControlLimits limits;

    const mpc::ErrorState initial_error =
        mpc::trackingError(
            state,
            mpc::referenceAt(
                path,
                progress,
                kReferenceVelocity));

    bool observed_saturation = false;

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

        const mpc::IncrementalLqrControlResult result =
            mpc::computeIncrementalLqrControl(
                state,
                references,
                kDt,
                weights,
                previous_correction);

        // The controller must receive exactly the correction
        // remembered by the caller during the previous iteration.
        EXPECT_TRUE(
            result.previous_correction.isApprox(
                previous_correction,
                kTolerance));

        const mpc::Input safe_command =
            mpc::clampInput(
                result.command,
                limits);

        const bool command_was_saturated =
            std::abs(
                safe_command.linear_velocity -
                result.command.linear_velocity) >
                kTolerance ||
            std::abs(
                safe_command.angular_velocity -
                result.command.angular_velocity) >
                kTolerance;

        if (command_was_saturated) {
            observed_saturation = true;
        }

        ASSERT_GE(
            safe_command.linear_velocity,
            limits.minimum_linear_velocity -
                kTolerance);

        ASSERT_LE(
            safe_command.linear_velocity,
            limits.maximum_linear_velocity +
                kTolerance);

        ASSERT_LE(
            std::abs(
                safe_command.angular_velocity),
            limits.maximum_absolute_angular_velocity +
                kTolerance);

        Eigen::Vector2d applied_correction;

        applied_correction(0) =
            safe_command.linear_velocity -
            references.front().input.linear_velocity;

        applied_correction(1) =
            safe_command.angular_velocity -
            references.front().input.angular_velocity;

        // If saturation occurred, the requested correction
        // must differ from the correction actually applied.
        if (command_was_saturated) {
            EXPECT_FALSE(
                applied_correction.isApprox(
                    result.correction,
                    kTolerance));
        }

        // Save only what the simulated robot really executes.
        previous_correction =
            applied_correction;

        state =
            mpc::propagate(
                state,
                safe_command,
                kDt);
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

    const mpc::ErrorState final_error =
        mpc::trackingError(
            state,
            final_reference);

    // Ensure the test really exercised the saturation logic.
    EXPECT_TRUE(observed_saturation);

    EXPECT_LT(
        std::abs(final_error.lateral),
        std::abs(initial_error.lateral));

    EXPECT_LT(
        std::abs(final_error.yaw),
        std::abs(initial_error.yaw));

    EXPECT_LT(
        std::abs(final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(final_error.yaw),
        0.01);
}

TEST(
    ClosedLoop,
    BoxMpcColdAndWarmStartProduceEquivalentTracking)
{
    const BoxMpcClosedLoopMetrics cold =
        runBoxMpcClosedLoop(false);

    const BoxMpcClosedLoopMetrics warm =
        runBoxMpcClosedLoop(true);

    EXPECT_TRUE(cold.all_solves_converged);
    EXPECT_TRUE(warm.all_solves_converged);

    EXPECT_TRUE(cold.all_commands_within_limits);
    EXPECT_TRUE(warm.all_commands_within_limits);

    EXPECT_LT(
        std::abs(cold.final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(cold.final_error.yaw),
        0.01);

    EXPECT_LT(
        std::abs(warm.final_error.lateral),
        0.02);

    EXPECT_LT(
        std::abs(warm.final_error.yaw),
        0.01);

    // Warm start只能影响求解过程，不应该明显改变控制结果。
    EXPECT_NEAR(
        cold.final_error.lateral,
        warm.final_error.lateral,
        1.0e-6);

    EXPECT_NEAR(
        cold.final_error.yaw,
        warm.final_error.yaw,
        1.0e-6);

    RecordProperty(
        "cold_total_iterations",
        std::to_string(cold.total_iterations));

    RecordProperty(
        "warm_total_iterations",
        std::to_string(warm.total_iterations));

    RecordProperty(
        "cold_maximum_iterations",
        std::to_string(cold.maximum_iterations));

    RecordProperty(
        "warm_maximum_iterations",
        std::to_string(warm.maximum_iterations));

    RecordProperty(
        "cold_total_compute_us",
        std::to_string(
            std::chrono::duration_cast<
                std::chrono::microseconds>(
                    cold.total_compute_time).count()));

    RecordProperty(
        "warm_total_compute_us",
        std::to_string(
            std::chrono::duration_cast<
                std::chrono::microseconds>(
                    warm.total_compute_time).count()));

    RecordProperty(
        "cold_maximum_residual",
        std::to_string(
            cold.maximum_projected_gradient_norm));

    RecordProperty(
        "warm_maximum_residual",
        std::to_string(
            warm.maximum_projected_gradient_norm));
}
