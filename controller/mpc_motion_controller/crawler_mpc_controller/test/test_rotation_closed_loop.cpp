// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/mission.hpp"
#include "crawler_mpc_controller/core/mission_supervisor.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/rotation_reference.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi =
    3.14159265358979323846;

constexpr double kDt = 0.1;

constexpr std::size_t kHorizonSteps = 20U;

constexpr std::size_t kMaximumSimulationSteps = 500U;

constexpr double kNumericalTolerance = 1.0e-9;

mpc::LqrWeights makeRotationWeights()
{
    mpc::LqrWeights weights;

    weights.state_cost.setZero();

    weights.state_cost.diagonal() <<
        1.0,
        1.0,
        20.0;

    weights.input_cost.setZero();

    weights.input_cost.diagonal() <<
        0.1,
        0.1;

    weights.terminal_cost =
        weights.state_cost;

    return weights;
}

} // namespace

TEST(
    RotationClosedLoop,
    BoxMpcRotatesToSegmentHeading)
{
    mpc::State state;

    state.x = 1.0;
    state.y = -0.5;
    state.yaw = 0.0;

    const double initial_x = state.x;
    const double initial_y = state.y;

    mpc::MissionSegment segment;

    segment.start.x = state.x;
    segment.start.y = state.y;

    segment.goal.x = state.x;
    segment.goal.y = state.y + 1.0;

    segment.travel_direction =
        mpc::TravelDirection::Forward;
    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    const mpc::SegmentEntryDecision
        initial_decision =
            mpc::decideSegmentEntry(
                segment,
                state,
                0.0,
                supervisor_parameters);

    ASSERT_EQ(
        initial_decision.action,
        mpc::SegmentEntryAction::Rotate);

    EXPECT_NEAR(
        initial_decision.desired_yaw,
        0.5 * kPi,
        kNumericalTolerance);

    const double desired_yaw =
        initial_decision.desired_yaw;

    mpc::RotationReferenceParameters
        rotation_parameters;

    rotation_parameters.maximum_angular_velocity =
        0.18;

    rotation_parameters.maximum_angular_deceleration =
        0.25;

    const mpc::LqrWeights weights =
        makeRotationWeights();

    mpc::ControlLimits limits;

    limits.minimum_linear_velocity = -0.08;
    limits.maximum_linear_velocity = 0.08;

    limits.maximum_absolute_angular_velocity =
        0.075;

    mpc::BoxQpOptions options;

    options.maximum_iterations = 1000U;
    options.tolerance = 1.0e-8;

    Eigen::VectorXd previous_decision;

    bool reached_target = false;

    bool observed_reference_above_limit = false;

    for (std::size_t step = 0;
         step < kMaximumSimulationSteps;
         ++step) {
        const std::vector<mpc::Reference> references =
            mpc::generateRotationReferenceHorizon(
                state,
                desired_yaw,
                rotation_parameters,
                kDt,
                kHorizonSteps);

        ASSERT_EQ(
            references.size(),
            kHorizonSteps + 1U);

        const mpc::BoxMpcControlResult result =
            mpc::computeBoxConstrainedMpcControl(
                state,
                references,
                kDt,
                weights,
                limits,
                previous_decision,
                options);

        ASSERT_TRUE(
            result.qp_solution.converged)
            << "QP failed at step " << step;
        if (std::abs(
                references.front()
                    .input.angular_velocity) >
            limits.maximum_absolute_angular_velocity +
                kNumericalTolerance) {
            observed_reference_above_limit = true;
        }

        EXPECT_GE(
            result.command.linear_velocity,
            limits.minimum_linear_velocity -
                kNumericalTolerance);

        EXPECT_LE(
            result.command.linear_velocity,
            limits.maximum_linear_velocity +
                kNumericalTolerance);

        EXPECT_LE(
            std::abs(
                result.command.angular_velocity),
            limits.maximum_absolute_angular_velocity +
                kNumericalTolerance);

        EXPECT_NEAR(
            result.command.linear_velocity,
            0.0,
            1.0e-8);
        state =
            mpc::propagate(
                state,
                result.command,
                kDt);

        previous_decision =
            result.qp_solution.decision;
        const double remaining_yaw_error =
            mpc::wrapAngle(
                desired_yaw -
                state.yaw);

        const bool yaw_is_aligned =
            std::abs(remaining_yaw_error) <
            1.0e-3;

        const bool angular_motion_is_small =
            std::abs(
                result.command.angular_velocity) <
            1.0e-3;

        if (yaw_is_aligned &&
            angular_motion_is_small) {
            reached_target = true;
            break;
        }
    }
    EXPECT_TRUE(reached_target);

    EXPECT_TRUE(observed_reference_above_limit);

    EXPECT_NEAR(
        state.x,
        initial_x,
        1.0e-6);

    EXPECT_NEAR(
        state.y,
        initial_y,
        1.0e-6);

    EXPECT_NEAR(
        mpc::wrapAngle(
            desired_yaw -
            state.yaw),
        0.0,
        1.0e-3);

    const mpc::SegmentEntryDecision
        final_decision =
            mpc::decideSegmentEntry(
                segment,
                state,
                0.0,
                supervisor_parameters);

    EXPECT_EQ(
        final_decision.action,
        mpc::SegmentEntryAction::Track);
}
