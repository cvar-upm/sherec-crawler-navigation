// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/mission_control.hpp"
#include "crawler_mpc_controller/core/mission_executor.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

mpc::MissionControlParameters makeControlParameters()
{
    mpc::MissionControlParameters parameters;

    parameters.dt = 0.1;
    parameters.horizon_steps = 20U;

    parameters.tracking_weights.state_cost.setZero();
    parameters.tracking_weights.state_cost.diagonal() <<
        1.0,
        20.0,
        5.0;

    parameters.tracking_weights.input_cost.setZero();
    parameters.tracking_weights.input_cost.diagonal() <<
        0.1,
        0.1;

    parameters.tracking_weights.terminal_cost =
        parameters.tracking_weights.state_cost;

    parameters.rotation_weights.state_cost.setZero();
    parameters.rotation_weights.state_cost.diagonal() <<
        1.0,
        1.0,
        20.0;

    parameters.rotation_weights.input_cost.setZero();
    parameters.rotation_weights.input_cost.diagonal() <<
        0.1,
        0.1;

    parameters.rotation_weights.terminal_cost =
        parameters.rotation_weights.state_cost;

    parameters.tracking_limits.minimum_linear_velocity =
        -0.08;

    parameters.tracking_limits.maximum_linear_velocity =
        0.08;

    parameters.tracking_limits
        .maximum_absolute_angular_velocity =
        0.075;

    parameters.rotation_limits.minimum_linear_velocity =
        0.0;

    parameters.rotation_limits.maximum_linear_velocity =
        0.0;

    parameters.rotation_limits
        .maximum_absolute_angular_velocity =
        0.18;

    parameters.qp_options.maximum_iterations =
        1000U;

    parameters.qp_options.tolerance =
        1.0e-8;

    return parameters;
}

mpc::MissionSegment makeHorizontalSegment()
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 1.0;
    segment.goal.y = 0.0;

    segment.travel_direction =
        mpc::TravelDirection::Forward;

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    return segment;
}

mpc::MissionSegment makeVerticalSegment()
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 0.0;
    segment.goal.y = 1.0;

    segment.travel_direction =
        mpc::TravelDirection::Forward;

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    return segment;
}

} // namespace

TEST(
    MissionControl,
    IdleMissionProducesZeroCommand)
{
    mpc::MissionExecutionState execution;
    const mpc::State current_state;

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            makeControlParameters());

    EXPECT_DOUBLE_EQ(
        result.command.linear_velocity,
        0.0);

    EXPECT_DOUBLE_EQ(
        result.command.angular_velocity,
        0.0);

    EXPECT_FALSE(result.cutting_requested);
    EXPECT_FALSE(result.qp_attempted);
    EXPECT_FALSE(result.qp_converged);
}

TEST(
    MissionControl,
    WaitingForStopProducesZeroCommand)
{
    mpc::MissionSegment segment =
        makeVerticalSegment();

    segment.cutting = true;

    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.05,
            makeControlParameters()
                .execution
                .supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.05,
            0.0,
            makeControlParameters());

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);

    EXPECT_DOUBLE_EQ(
        result.command.linear_velocity,
        0.0);

    EXPECT_DOUBLE_EQ(
        result.command.angular_velocity,
        0.0);

    EXPECT_TRUE(result.cutting_requested);
    EXPECT_FALSE(result.qp_attempted);
}

TEST(
    MissionControl,
    WaitingForStopDeceleratesWithinAccelerationLimits)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {makeVerticalSegment()},
            current_state,
            0.05,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);

    execution.previous_command.linear_velocity = 0.05;
    execution.previous_command.angular_velocity = 0.02;

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.05,
            0.02,
            parameters);

    EXPECT_NEAR(
        result.command.linear_velocity,
        0.05 -
            parameters.acceleration_limits
                .maximum_linear_acceleration *
                parameters.dt,
        1.0e-12);

    EXPECT_NEAR(
        result.command.angular_velocity,
        0.0,
        1.0e-12);

    EXPECT_NEAR(
        execution.previous_command.linear_velocity,
        result.command.linear_velocity,
        1.0e-12);
}

TEST(
    MissionControl,
    RejectsInvalidAccelerationLimits)
{
    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {makeVerticalSegment()},
            current_state,
            0.05,
            makeControlParameters()
                .execution
                .supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);

    mpc::MissionControlParameters parameters =
        makeControlParameters();

    parameters.acceleration_limits
        .maximum_linear_acceleration = 0.0;

    EXPECT_THROW(
        mpc::stepMissionControl(
            execution,
            current_state,
            0.05,
            0.0,
            parameters),
        std::invalid_argument);

    parameters = makeControlParameters();

    parameters.acceleration_limits
        .maximum_angular_acceleration =
        std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        mpc::stepMissionControl(
            execution,
            current_state,
            0.05,
            0.0,
            parameters),
        std::invalid_argument);
}

TEST(
    MissionControl,
    RotatingModeProducesInPlaceRotationCommand)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Rotating);

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            parameters);

    EXPECT_TRUE(result.qp_attempted);
    EXPECT_TRUE(result.qp_converged);

    EXPECT_NEAR(
        result.command.linear_velocity,
        0.0,
        1.0e-12);

    EXPECT_GT(
        result.command.angular_velocity,
        0.0);

    EXPECT_LE(
        std::abs(result.command.angular_velocity),
        parameters.rotation_limits
            .maximum_absolute_angular_velocity +
            1.0e-12);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        2 * static_cast<Eigen::Index>(
                parameters.horizon_steps));
}

TEST(
    MissionControl,
    TrackingModeProducesForwardCommand)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const mpc::MissionSegment segment =
        makeHorizontalSegment();

    mpc::State current_state;
    current_state.yaw = 0.0;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            parameters);

    EXPECT_TRUE(result.qp_attempted);
    EXPECT_TRUE(result.qp_converged);

    EXPECT_GT(
        result.command.linear_velocity,
        0.0);

    EXPECT_LE(
        result.command.linear_velocity,
        parameters.tracking_limits
            .maximum_linear_velocity +
            1.0e-12);

    EXPECT_LE(
        std::abs(result.command.angular_velocity),
        parameters.tracking_limits
            .maximum_absolute_angular_velocity +
            1.0e-12);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        2 * static_cast<Eigen::Index>(
                parameters.horizon_steps));
}

TEST(
    MissionControl,
    EmergencyProducesZeroCommandAndDisablesCutting)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    mpc::MissionSegment segment =
        makeHorizontalSegment();

    segment.cutting = true;

    const mpc::State current_state;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            parameters.execution.supervisor);

    mpc::requestMissionEmergency(execution);

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Emergency);

    EXPECT_DOUBLE_EQ(
        result.command.linear_velocity,
        0.0);

    EXPECT_DOUBLE_EQ(
        result.command.angular_velocity,
        0.0);

    EXPECT_FALSE(result.cutting_requested);
    EXPECT_FALSE(result.qp_attempted);
}

TEST(
    MissionControl,
    QpNonConvergenceEntersEmergency)
{
    mpc::MissionControlParameters parameters =
        makeControlParameters();

    // The solver is allowed to run, but it does not have
    // enough iterations to reach this strict tolerance.
    parameters.qp_options.maximum_iterations = 1U;
    parameters.qp_options.tolerance = 1.0e-14;

    mpc::MissionSegment segment =
        makeHorizontalSegment();

    segment.cutting = true;

    // Give the controller a real tracking error.
    // Therefore, the zero correction is not already optimal.
    mpc::State current_state;

    current_state.x = 0.0;
    current_state.y = 0.10;
    current_state.yaw = 0.10;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    // Put a valid, non-empty warm start into the execution
    // state so that the test can verify it is cleared.
    execution.previous_mpc_decision =
        Eigen::VectorXd::Zero(
            2 * static_cast<Eigen::Index>(
                    parameters.horizon_steps));

    ASSERT_GT(
        execution.previous_mpc_decision.size(),
        0);

    ASSERT_TRUE(
        mpc::isCuttingRequested(execution));

    const mpc::MissionControlResult result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            parameters);

    // The QP was really called.
    EXPECT_TRUE(result.qp_attempted);

    // It completed its one allowed iteration without converging.
    EXPECT_FALSE(result.qp_converged);

    EXPECT_EQ(
        result.qp_iterations,
        1U);

    // The mission controller must enter its safe state.
    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Emergency);

    // Never use the intermediate command from an unconverged QP.
    EXPECT_DOUBLE_EQ(
        result.command.linear_velocity,
        0.0);

    EXPECT_DOUBLE_EQ(
        result.command.angular_velocity,
        0.0);

    // Cutting must be disabled in Emergency.
    EXPECT_FALSE(result.cutting_requested);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));

    // The old MPC solution must not survive the failure.
    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);

    const mpc::MissionControlResult next_result =
        mpc::stepMissionControl(
            execution,
            current_state,
            0.0,
            0.0,
            parameters);

    // Emergency is latched. It does not automatically return
    // to Running on the next control cycle.
    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Emergency);

    // No new QP should be attempted while in Emergency.
    EXPECT_FALSE(next_result.qp_attempted);
    EXPECT_FALSE(next_result.qp_converged);

    EXPECT_EQ(
        next_result.qp_iterations,
        0U);

    EXPECT_DOUBLE_EQ(
        next_result.command.linear_velocity,
        0.0);

    EXPECT_DOUBLE_EQ(
        next_result.command.angular_velocity,
        0.0);

    EXPECT_FALSE(next_result.cutting_requested);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}
