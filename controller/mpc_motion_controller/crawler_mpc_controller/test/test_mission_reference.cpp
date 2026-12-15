// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/mission_reference.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;
constexpr double kPi =
    3.14159265358979323846;

mpc::MissionSegment makeUnitSegment()
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.start.y = 0.0;
    segment.goal.x = 1.0;
    segment.goal.y = 0.0;

    return segment;
}

}  // namespace

TEST(MissionReference, ForwardPassUsesPositiveVelocity)
{
    mpc::MissionSegment segment =
        makeUnitSegment();

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    segment.travel_direction =
        mpc::TravelDirection::Forward;

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = 0.08;

    const std::vector<mpc::Reference> references =
        mpc::generateSegmentReferenceHorizon(
            segment,
            0.0,
            parameters,
            0.1,
            2);

    ASSERT_EQ(references.size(), 3U);

    EXPECT_NEAR(
        references[0].state.yaw,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[0].input.linear_velocity,
        0.08,
        kTolerance);

    EXPECT_LT(
        references[0].state.x,
        references[1].state.x);

    EXPECT_LT(
        references[1].state.x,
        references[2].state.x);
}

TEST(MissionReference, BackwardPassReversesYawAndVelocity)
{
    mpc::MissionSegment segment =
        makeUnitSegment();

    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    segment.travel_direction =
        mpc::TravelDirection::Backward;

    mpc::SegmentReferenceParameters parameters;
    parameters.backward_cruise_speed = 0.04;

    const std::vector<mpc::Reference> references =
        mpc::generateSegmentReferenceHorizon(
            segment,
            0.0,
            parameters,
            0.1,
            2);

    ASSERT_EQ(references.size(), 3U);

    EXPECT_NEAR(
        std::cos(references[0].state.yaw),
        -1.0,
        kTolerance);

    EXPECT_NEAR(
        std::sin(references[0].state.yaw),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[0].input.linear_velocity,
        -0.04,
        kTolerance);

    // 虽然速度为负，但几何位置仍然向goal前进。
    EXPECT_LT(
        references[0].state.x,
        references[1].state.x);
}

TEST(MissionReference, PassContinuesBeyondSegmentGoal)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 0.01;
    segment.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = 0.08;

    const std::vector<mpc::Reference> references =
        mpc::generateSegmentReferenceHorizon(
            segment,
            0.0,
            parameters,
            0.1,
            2);

    ASSERT_EQ(references.size(), 3U);

    EXPECT_NEAR(
        references[0].state.x,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[1].state.x,
        0.008,
        kTolerance);

    EXPECT_NEAR(
        references[2].state.x,
        0.016,
        kTolerance);

    EXPECT_GT(
        references[2].state.x,
        segment.goal.x);

    EXPECT_NEAR(
        references[2].input.linear_velocity,
        0.08,
        kTolerance);
}

TEST(MissionReference, StopBrakesAndDoesNotPassGoal)
{
    mpc::MissionSegment segment;
    segment.start.x = 0.0;
    segment.goal.x = 0.01;
    segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = 0.08;
    parameters.maximum_deceleration = 0.07;

    const std::vector<mpc::Reference> references =
        mpc::generateSegmentReferenceHorizon(
            segment,
            0.0,
            parameters,
            0.1,
            20);

    ASSERT_EQ(references.size(), 21U);

    for (const mpc::Reference& reference :
         references) {
        EXPECT_LE(
            reference.state.x,
            segment.goal.x +
                kTolerance);
    }

    EXPECT_NEAR(
        references.back().state.x,
        segment.goal.x,
        kTolerance);

    EXPECT_NEAR(
        references.back().input.linear_velocity,
        0.0,
        kTolerance);
}

TEST(MissionReference, RejectsInvalidParameters)
{
    const mpc::MissionSegment segment =
        makeUnitSegment();

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = -0.08;

    EXPECT_THROW(
        mpc::generateSegmentReferenceHorizon(
            segment,
            0.0,
            parameters,
            0.1,
            10),
        std::invalid_argument);
}

TEST(
    MissionReference,
    PassHorizonContinuesIntoFollowingSegment)
{
    mpc::MissionSegment first;
    first.start.x = 0.0;
    first.start.y = 0.0;
    first.goal.x = 0.01;
    first.goal.y = 0.0;
    first.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::MissionSegment second;
    second.start = first.goal;
    second.goal.x = 0.01;
    second.goal.y = 0.10;
    second.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = 0.08;

    const std::vector<mpc::Reference> references =
        mpc::generateMissionReferenceHorizon(
            {first, second},
            0,
            0.0,
            parameters,
            0.1,
            2);

    ASSERT_EQ(references.size(), 3U);

    EXPECT_NEAR(
        references[0].state.x,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[0].state.y,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[1].state.x,
        0.008,
        kTolerance);

    EXPECT_NEAR(
        references[1].state.y,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[2].state.x,
        0.01,
        kTolerance);

    EXPECT_NEAR(
        references[2].state.y,
        0.006,
        kTolerance);
}

TEST(
    MissionReference,
    StopHorizonDoesNotEnterFollowingSegment)
{
    mpc::MissionSegment first;
    first.start.x = 0.0;
    first.goal.x = 0.01;
    first.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    mpc::MissionSegment second;
    second.start = first.goal;
    second.goal.x = 0.01;
    second.goal.y = 1.0;

    mpc::SegmentReferenceParameters parameters;

    const std::vector<mpc::Reference> references =
        mpc::generateMissionReferenceHorizon(
            {first, second},
            0,
            0.0,
            parameters,
            0.1,
            20);

    ASSERT_EQ(references.size(), 21U);

    for (const mpc::Reference& reference :
         references) {
        EXPECT_NEAR(
            reference.state.y,
            0.0,
            kTolerance);

        EXPECT_LE(
            reference.state.x,
            first.goal.x +
                kTolerance);
    }

    EXPECT_NEAR(
        references.back().input.linear_velocity,
        0.0,
        kTolerance);
}

TEST(
    MissionReference,
    PassTransitionUsesFollowingSegmentDirection)
{
    mpc::MissionSegment first;
    first.start.x = 0.0;
    first.goal.x = 0.008;
    first.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::MissionSegment second;
    second.start = first.goal;
    second.goal.x = 1.0;
    second.travel_direction =
        mpc::TravelDirection::Backward;
    second.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::SegmentReferenceParameters parameters;
    parameters.forward_cruise_speed = 0.08;
    parameters.backward_cruise_speed = 0.04;

    const std::vector<mpc::Reference> references =
        mpc::generateMissionReferenceHorizon(
            {first, second},
            0,
            0.0,
            parameters,
            0.1,
            1);

    ASSERT_EQ(references.size(), 2U);

    EXPECT_NEAR(
        references[0].input.linear_velocity,
        0.08,
        kTolerance);

    EXPECT_NEAR(
        references[1].state.x,
        0.008,
        kTolerance);

    EXPECT_NEAR(
        references[1].input.linear_velocity,
        -0.04,
        kTolerance);

    EXPECT_NEAR(
        std::cos(references[1].state.yaw),
        -1.0,
        kTolerance);
}

TEST(
    MissionReference,
    RejectsDiscontinuousMissionSegments)
{
    mpc::MissionSegment first;
    first.start.x = 0.0;
    first.goal.x = 1.0;

    mpc::MissionSegment second;
    second.start.x = 2.0;
    second.goal.x = 3.0;

    const mpc::SegmentReferenceParameters parameters;

    EXPECT_THROW(
        mpc::generateMissionReferenceHorizon(
            {first, second},
            0,
            0.0,
            parameters,
            0.1,
            10),
        std::invalid_argument);
}

TEST(
    MissionReference,
    RejectsEmptyMissionAndInvalidActiveIndex)
{
    const mpc::SegmentReferenceParameters parameters;

    EXPECT_THROW(
        mpc::generateMissionReferenceHorizon(
            {},
            0,
            0.0,
            parameters,
            0.1,
            10),
        std::invalid_argument);

    const mpc::MissionSegment segment =
        makeUnitSegment();

    EXPECT_THROW(
        mpc::generateMissionReferenceHorizon(
            {segment},
            1,
            0.0,
            parameters,
            0.1,
            10),
        std::out_of_range);
}
