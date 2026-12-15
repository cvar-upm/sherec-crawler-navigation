// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/mission_executor.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi =
    3.14159265358979323846;

mpc::MissionSegment makeVerticalSegment()
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 0.0;
    segment.goal.y = 1.0;

    segment.travel_direction =
        mpc::TravelDirection::Forward;

    return segment;
}

} // namespace

TEST(
    MissionExecutor,
    DefaultStateIsIdle)
{
    const mpc::MissionExecutionState execution;

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Idle);

    EXPECT_TRUE(execution.segments.empty());

    EXPECT_EQ(
        execution.active_segment_index,
        0U);

    EXPECT_DOUBLE_EQ(
        execution.progress,
        0.0);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}

TEST(
    MissionExecutor,
    AlignedRobotStartsTracking)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;

    current_state.x = 0.0;
    current_state.y = 0.25;
    current_state.yaw = 0.5 * kPi;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    const mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    ASSERT_EQ(execution.segments.size(), 1U);

    EXPECT_EQ(
        execution.active_segment_index,
        0U);

    EXPECT_NEAR(
        execution.progress,
        0.25,
        1.0e-12);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}

TEST(
    MissionExecutor,
    MisalignedMovingRobotWaitsForStop)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;

    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    const mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.05,
            supervisor_parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);
}

TEST(
    MissionExecutor,
    MisalignedStoppedRobotStartsRotating)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;

    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    const mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Rotating);
}

TEST(
    MissionExecutor,
    RejectsEmptyMission)
{
    const mpc::State current_state;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    EXPECT_THROW(
        mpc::startMissionExecution(
            {},
            current_state,
            0.0,
            supervisor_parameters),
        std::invalid_argument);
}

TEST(
    MissionExecutor,
    RejectsNonFiniteCurrentState)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;

    current_state.yaw =
        std::numeric_limits<double>::quiet_NaN();

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    EXPECT_THROW(
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters),
        std::invalid_argument);
}

TEST(
    MissionExecutor,
    ResetReturnsExecutionToIdle)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;
    current_state.yaw = 0.5 * kPi;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    execution.previous_mpc_decision =
        Eigen::VectorXd::Ones(6);

    mpc::resetMissionExecution(execution);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Idle);

    EXPECT_TRUE(execution.segments.empty());

    EXPECT_EQ(
        execution.active_segment_index,
        0U);

    EXPECT_DOUBLE_EQ(
        execution.progress,
        0.0);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}

TEST(
    MissionExecutor,
    WaitingForStopTransitionsToRotating)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.05,
            supervisor_parameters);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::WaitingForStop);

    execution.previous_mpc_decision =
        Eigen::VectorXd::Ones(6);

    const mpc::MissionExecutionParameters parameters;

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.0,
        0.0,
        parameters);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Rotating);

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}

TEST(
    MissionExecutor,
    RotationRequiresAlignedYawAndSmallAngularVelocity)
{
    const mpc::MissionSegment segment =
        makeVerticalSegment();

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Rotating);

    current_state.yaw = 0.5 * kPi;

    const mpc::MissionExecutionParameters parameters;

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.0,
        0.05,
        parameters);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Rotating);

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.0,
        0.0,
        parameters);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);
}

TEST(
    MissionExecutor,
    PassAdvancesToFollowingSegmentAndUpdatesCutting)
{
    mpc::MissionSegment first_segment;

    first_segment.start.x = 0.0;
    first_segment.goal.x = 1.0;

    first_segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    first_segment.cutting = false;

    mpc::MissionSegment second_segment;

    second_segment.start.x = 1.0;
    second_segment.goal.x = 2.0;

    second_segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    second_segment.cutting = true;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {first_segment, second_segment},
            current_state,
            0.05,
            supervisor_parameters);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));

    current_state.x = 1.10;

    execution.previous_mpc_decision =
        Eigen::VectorXd::Ones(6);

    const mpc::MissionExecutionParameters parameters;

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.05,
        0.0,
        parameters);

    EXPECT_EQ(
        execution.active_segment_index,
        1U);

    EXPECT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    EXPECT_NEAR(
        execution.progress,
        0.10,
        1.0e-12);

    EXPECT_TRUE(
        mpc::isCuttingRequested(execution));

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}

TEST(
    MissionExecutor,
    FinalStopCompletesOnlyAfterRobotStops)
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.goal.x = 1.0;

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    current_state.x = 0.98;

    const mpc::MissionExecutionParameters parameters;

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.04,
        0.0,
        parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    mpc::updateMissionExecution(
        execution,
        current_state,
        0.0,
        0.0,
        parameters);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));
}

TEST(
    MissionExecutor,
    EmergencyDisablesCuttingAndClearsWarmStart)
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.goal.x = 1.0;

    segment.cutting = true;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters
        supervisor_parameters;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            {segment},
            current_state,
            0.0,
            supervisor_parameters);

    ASSERT_TRUE(
        mpc::isCuttingRequested(execution));

    execution.previous_mpc_decision =
        Eigen::VectorXd::Ones(6);

    mpc::requestMissionEmergency(execution);

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Emergency);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));

    EXPECT_EQ(
        execution.previous_mpc_decision.size(),
        0);
}
