// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/mission_supervisor.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi =
    3.14159265358979323846;

mpc::MissionSegment makeForwardUnitSegment()
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 1.0;
    segment.goal.y = 0.0;

    segment.travel_direction =
        mpc::TravelDirection::Forward;

    return segment;
}

mpc::MissionSegment makePassSegment(
    const double start_x,
    const double start_y,
    const double goal_x,
    const double goal_y)
{
    mpc::MissionSegment segment;

    segment.start.x = start_x;
    segment.start.y = start_y;

    segment.goal.x = goal_x;
    segment.goal.y = goal_y;

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    return segment;
}

} // namespace

TEST(
    MissionSupervisor,
    AlignedForwardSegmentStartsTracking)
{
    const mpc::MissionSegment segment =
        makeForwardUnitSegment();

    mpc::State current_state;
    current_state.yaw = 0.1;

    const mpc::MissionSupervisorParameters parameters;

    const mpc::SegmentEntryDecision decision =
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.05,
            parameters);

    EXPECT_EQ(
        decision.action,
        mpc::SegmentEntryAction::Track);

    EXPECT_NEAR(
        decision.desired_yaw,
        0.0,
        1.0e-12);

    EXPECT_NEAR(
        decision.yaw_error,
        -0.1,
        1.0e-12);
}

TEST(
    MissionSupervisor,
    BackwardSegmentUsesOppositeHeading)
{
    mpc::MissionSegment segment =
        makeForwardUnitSegment();

    segment.travel_direction =
        mpc::TravelDirection::Backward;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters parameters;

    const mpc::SegmentEntryDecision decision =
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.0,
            parameters);

    EXPECT_EQ(
        decision.action,
        mpc::SegmentEntryAction::Rotate);

    EXPECT_NEAR(
        std::abs(decision.desired_yaw),
        kPi,
        1.0e-12);

    EXPECT_NEAR(
        std::abs(decision.yaw_error),
        kPi,
        1.0e-12);
}

TEST(
    MissionSupervisor,
    MisalignedMovingRobotWaitsForStop)
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 0.0;
    segment.goal.y = 1.0;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters parameters;

    const mpc::SegmentEntryDecision decision =
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.05,
            parameters);

    EXPECT_EQ(
        decision.action,
        mpc::SegmentEntryAction::WaitForStop);

    EXPECT_NEAR(
        decision.desired_yaw,
        0.5 * kPi,
        1.0e-12);

    EXPECT_NEAR(
        decision.yaw_error,
        0.5 * kPi,
        1.0e-12);
}

TEST(
    MissionSupervisor,
    MisalignedStoppedRobotStartsRotation)
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = 0.0;
    segment.goal.y = 1.0;

    mpc::State current_state;
    current_state.yaw = 0.0;

    const mpc::MissionSupervisorParameters parameters;

    const mpc::SegmentEntryDecision decision =
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.0,
            parameters);

    EXPECT_EQ(
        decision.action,
        mpc::SegmentEntryAction::Rotate);
}

TEST(
    MissionSupervisor,
    AngleWrappingAvoidsFalseLargeError)
{
    mpc::MissionSegment segment;

    segment.start.x = 0.0;
    segment.start.y = 0.0;

    segment.goal.x = -1.0;
    segment.goal.y = 0.0;

    mpc::State current_state;
    current_state.yaw = -kPi + 0.05;

    mpc::MissionSupervisorParameters parameters;
    parameters.rotate_threshold = 0.1;

    const mpc::SegmentEntryDecision decision =
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.0,
            parameters);

    EXPECT_EQ(
        decision.action,
        mpc::SegmentEntryAction::Track);

    EXPECT_NEAR(
        decision.yaw_error,
        -0.05,
        1.0e-12);
}

TEST(
    MissionSupervisor,
    RejectsInvalidParametersAndVelocity)
{
    const mpc::MissionSegment segment =
        makeForwardUnitSegment();

    const mpc::State current_state;

    mpc::MissionSupervisorParameters parameters;
    parameters.rotate_threshold = -0.1;

    EXPECT_THROW(
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.0,
            parameters),
        std::invalid_argument);

    parameters.rotate_threshold = 0.22;

    const double invalid_velocity =
        std::numeric_limits<double>::quiet_NaN();

    EXPECT_THROW(
        mpc::decideSegmentEntry(
            segment,
            current_state,
            invalid_velocity,
            parameters),
        std::invalid_argument);
}

TEST(
    MissionSupervisor,
    RejectsZeroLengthSegment)
{
    mpc::MissionSegment segment;

    segment.start.x = 1.0;
    segment.start.y = 2.0;

    segment.goal = segment.start;

    const mpc::State current_state;
    const mpc::MissionSupervisorParameters parameters;

    EXPECT_THROW(
        mpc::decideSegmentEntry(
            segment,
            current_state,
            0.0,
            parameters),
        std::invalid_argument);
}

TEST(
    MissionSupervisor,
    KeepsPassBeforeStraightContinuation)
{
    const std::vector<mpc::MissionSegment> resolved =
        mpc::stopAtInfeasiblePassTargets(
            {
                makePassSegment(0.0, 0.0, 1.0, 0.0),
                makePassSegment(1.0, 0.0, 2.0, 0.1)
            },
            mpc::MissionSupervisorParameters{});

    EXPECT_EQ(
        resolved[0].arrival_behavior,
        mpc::ArrivalBehavior::Pass);
}

TEST(
    MissionSupervisor,
    StopsAtPassBeforeSharpTurn)
{
    const std::vector<mpc::MissionSegment> resolved =
        mpc::stopAtInfeasiblePassTargets(
            {
                makePassSegment(0.0, 0.0, 1.0, 0.0),
                makePassSegment(1.0, 0.0, 1.0, 1.0)
            },
            mpc::MissionSupervisorParameters{});

    EXPECT_EQ(
        resolved[0].arrival_behavior,
        mpc::ArrivalBehavior::Stop);
}

TEST(
    MissionSupervisor,
    StopsAtPassBeforeDirectionChange)
{
    mpc::MissionSegment backward_segment =
        makePassSegment(1.0, 0.0, 0.0, 0.0);

    backward_segment.travel_direction =
        mpc::TravelDirection::Backward;

    const std::vector<mpc::MissionSegment> resolved =
        mpc::stopAtInfeasiblePassTargets(
            {
                makePassSegment(0.0, 0.0, 1.0, 0.0),
                backward_segment
            },
            mpc::MissionSupervisorParameters{});

    EXPECT_EQ(
        resolved[0].arrival_behavior,
        mpc::ArrivalBehavior::Stop);
}

TEST(
    MissionSupervisor,
    StopsAtFinalPassTarget)
{
    const std::vector<mpc::MissionSegment> resolved =
        mpc::stopAtInfeasiblePassTargets(
            {
                makePassSegment(0.0, 0.0, 1.0, 0.0),
                makePassSegment(1.0, 0.0, 2.0, 0.0)
            },
            mpc::MissionSupervisorParameters{});

    EXPECT_EQ(
        resolved[0].arrival_behavior,
        mpc::ArrivalBehavior::Pass);

    EXPECT_EQ(
        resolved[1].arrival_behavior,
        mpc::ArrivalBehavior::Stop);
}
