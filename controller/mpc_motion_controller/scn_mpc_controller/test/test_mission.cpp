// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <vector>
#include <stdexcept>

#include <gtest/gtest.h>

#include "scn_mpc_controller/core/mission.hpp"

namespace mpc = scn_mpc_controller::core;

TEST(Mission, EmptyTargetsProduceNoSegments)
{
    const mpc::State initial_pose;

    const std::vector<mpc::MissionTarget> targets;

    const std::vector<mpc::MissionSegment> segments =
        mpc::buildMissionSegments(
            initial_pose,
            targets);

    EXPECT_TRUE(segments.empty());
}

TEST(Mission, FirstSegmentStartsForwardWithoutToolState)
{
    mpc::State initial_pose;
    initial_pose.x = 0.0;
    initial_pose.y = 0.0;

    mpc::MissionTarget target;
    target.pose.x = 1.0;
    target.pose.y = 2.0;

    target.direction_after_target =
        mpc::TravelDirection::Backward;

    target.tool_state_after_target = 3;

    const std::vector<mpc::MissionSegment> segments =
        mpc::buildMissionSegments(
            initial_pose,
            {target});

    ASSERT_EQ(segments.size(), 1U);

    EXPECT_DOUBLE_EQ(
        segments[0].start.x,
        0.0);

    EXPECT_DOUBLE_EQ(
        segments[0].goal.x,
        1.0);

    EXPECT_EQ(
        segments[0].travel_direction,
        mpc::TravelDirection::Forward);

    EXPECT_EQ(segments[0].tool_state, 0U);

    EXPECT_EQ(
        segments[0].arrival_behavior,
        mpc::ArrivalBehavior::Stop);
}

TEST(Mission, TargetEffectsApplyToFollowingSegment)
{
    mpc::State initial_pose;

    mpc::MissionTarget target_0;
    target_0.pose.x = 1.0;
    target_0.arrival_behavior =
        mpc::ArrivalBehavior::Stop;
    target_0.direction_after_target =
        mpc::TravelDirection::Backward;

    mpc::MissionTarget target_1;
    target_1.pose.x = 2.0;
    target_1.arrival_behavior =
        mpc::ArrivalBehavior::Pass;
    target_1.direction_after_target =
        mpc::TravelDirection::Forward;
    target_1.tool_state_after_target = 3;

    mpc::MissionTarget target_2;
    target_2.pose.x = 3.0;
    target_2.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    const std::vector<mpc::MissionSegment> segments =
        mpc::buildMissionSegments(
            initial_pose,
            {target_0, target_1, target_2});

    ASSERT_EQ(segments.size(), 3U);

    // initial_pose -> target_0
    EXPECT_EQ(
        segments[0].travel_direction,
        mpc::TravelDirection::Forward);

    EXPECT_EQ(segments[0].tool_state, 0U);

    EXPECT_EQ(
        segments[0].arrival_behavior,
        mpc::ArrivalBehavior::Stop);

    // target_0 -> target_1
    EXPECT_EQ(
        segments[1].travel_direction,
        mpc::TravelDirection::Backward);

    EXPECT_EQ(segments[1].tool_state, 0U);

    EXPECT_EQ(
        segments[1].arrival_behavior,
        mpc::ArrivalBehavior::Pass);

    // target_1 -> target_2
    EXPECT_EQ(
        segments[2].travel_direction,
        mpc::TravelDirection::Forward);

    EXPECT_EQ(segments[2].tool_state, 3U);

    EXPECT_EQ(
        segments[2].arrival_behavior,
        mpc::ArrivalBehavior::Stop);

    // 所有路径段应该首尾相接。
    EXPECT_DOUBLE_EQ(
        segments[0].goal.x,
        segments[1].start.x);

    EXPECT_DOUBLE_EQ(
        segments[1].goal.x,
        segments[2].start.x);
}

TEST(Mission, EvaluatesSegmentGeometry)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.start.y = 0.0;
    segment.goal.x = 2.0;
    segment.goal.y = 0.0;

    mpc::State state;
    state.x = 0.5;
    state.y = 0.2;

    const mpc::SegmentGeometry geometry =
        mpc::evaluateSegmentGeometry(
            segment,
            state);

    EXPECT_NEAR(
        geometry.along,
        0.5,
        1.0e-12);

    EXPECT_NEAR(
        geometry.remaining,
        1.5,
        1.0e-12);

    EXPECT_NEAR(
        geometry.lateral,
        0.2,
        1.0e-12);
}

TEST(Mission, PassCompletesOnlyAfterCrossingEndPlane)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 2.0;
    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::State state;
    state.x = 1.99;

    EXPECT_FALSE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));

    state.x = 2.0;

    EXPECT_TRUE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));

    state.x = 2.1;

    EXPECT_TRUE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));
}

TEST(Mission, StopCompletesWithinArrivalTolerance)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 2.0;
    segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    mpc::State state;
    state.x = 1.97;

    EXPECT_FALSE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));

    state.x = 1.98;

    EXPECT_TRUE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));

    state.x = 2.1;

    EXPECT_TRUE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));
}

TEST(Mission, BackwardUsesSameGeometricEndPlane)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 2.0;
    segment.travel_direction =
        mpc::TravelDirection::Backward;
    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::State state;
    state.x = 2.01;
    state.yaw = 3.14159265358979323846;

    EXPECT_TRUE(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            0.025));
}

TEST(Mission, RejectsInvalidArrivalTolerance)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 1.0;

    const mpc::State state;

    EXPECT_THROW(
        mpc::hasReachedSegmentEnd(
            segment,
            state,
            -0.01),
        std::invalid_argument);
}
