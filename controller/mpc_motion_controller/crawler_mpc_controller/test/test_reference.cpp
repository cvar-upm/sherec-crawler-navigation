// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/reference.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1.0e-12;

} // namespace

TEST(Reference, BuildsHorizontalPath)
{
    mpc::State start;
    mpc::State goal;

    start.x = 1.0;
    start.y = 2.0;

    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_NEAR(path.length, 3.0, kTolerance);
    EXPECT_NEAR(path.heading, 0.0, kTolerance);
}

TEST(Reference, BuildsVerticalPath)
{
    mpc::State start;
    mpc::State goal;

    start.x = 1.0;
    start.y = 2.0;

    goal.x = 1.0;
    goal.y = 4.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_NEAR(path.length, 2.0, kTolerance);
    EXPECT_NEAR(
        path.heading,
        0.5 * kPi,
        kTolerance);
}

TEST(Reference, SamplesMiddleOfPath)
{
    mpc::State start;
    mpc::State goal;

    start.x = 1.0;
    start.y = 2.0;

    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const mpc::Reference reference =
        mpc::referenceAt(path, 1.5, 0.08);

    EXPECT_NEAR(reference.state.x, 2.5, kTolerance);
    EXPECT_NEAR(reference.state.y, 2.0, kTolerance);
    EXPECT_NEAR(reference.state.yaw, 0.0, kTolerance);

    EXPECT_NEAR(
        reference.input.linear_velocity,
        0.08,
        kTolerance);

    EXPECT_NEAR(
        reference.input.angular_velocity,
        0.0,
        kTolerance);
}

TEST(Reference, ClampsProgressBeforeStart)
{
    mpc::State start;
    mpc::State goal;

    start.x = 1.0;
    start.y = 2.0;

    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const mpc::Reference reference =
        mpc::referenceAt(path, -1.0, 0.08);

    EXPECT_NEAR(reference.state.x, 1.0, kTolerance);
    EXPECT_NEAR(reference.state.y, 2.0, kTolerance);
    EXPECT_NEAR(
        reference.input.linear_velocity,
        0.08,
        kTolerance);
}

TEST(Reference, ClampsProgressAfterGoalAndStops)
{
    mpc::State start;
    mpc::State goal;

    start.x = 1.0;
    start.y = 2.0;

    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const mpc::Reference reference =
        mpc::referenceAt(path, 4.0, 0.08);

    EXPECT_NEAR(reference.state.x, 4.0, kTolerance);
    EXPECT_NEAR(reference.state.y, 2.0, kTolerance);

    EXPECT_NEAR(
        reference.input.linear_velocity,
        0.0,
        kTolerance);
}

TEST(Reference, RejectsZeroLengthPath)
{
    mpc::State point;

    point.x = 1.0;
    point.y = 2.0;

    EXPECT_THROW(
        mpc::makeStraightPath(point, point),
        std::invalid_argument);
}

TEST(Reference, ProjectsOntoHorizontalPath)
{
    mpc::State start;
    start.x = 1.0;
    start.y = 2.0;

    mpc::State goal;
    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path = mpc::makeStraightPath(start, goal);

    mpc::State state;
    state.x = 2.25;
    state.y = 100.0;

    EXPECT_NEAR(
        mpc::projectProgress(path, state),
        1.25,
        kTolerance);
}

TEST(Reference, ProjectsOntoVerticalPath)
{
    mpc::State start;
    start.x = 1.0;
    start.y = 2.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 5.0;

    const mpc::StraightPath path = mpc::makeStraightPath(start, goal);

    mpc::State state;
    state.x = -20.0;
    state.y = 3.5;

    EXPECT_NEAR(
        mpc::projectProgress(path, state),
        1.5,
        kTolerance);
}

TEST(Reference, ClampsProjectedProgressBeforeStart)
{
    mpc::State start;
    start.x = 1.0;
    start.y = 2.0;

    mpc::State goal;
    goal.x = 4.0;
    goal.y = 2.0;

    const mpc::StraightPath path = mpc::makeStraightPath(start, goal);

    mpc::State state;
    state.x = -2.0;
    state.y = 10.0;

    EXPECT_NEAR(
        mpc::projectProgress(path, state),
        0.0,
        kTolerance);
}

TEST(Reference, ClampsProjectedProgressAfterGoal)
{
    mpc::State start;
    start.x = 1.0;
    start.y = 2.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 5.0;

    const mpc::StraightPath path = mpc::makeStraightPath(start, goal);

    mpc::State state;
    state.x = 30.0;
    state.y = 10.0;

    EXPECT_NEAR(
        mpc::projectProgress(path, state),
        3.0,
        kTolerance);
}

TEST(Reference, ProgressDoesNotMoveBackwards)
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
    state.x = 3.0;
    state.y = 2.0;

    const double previous_progress = 5.0;

    EXPECT_NEAR(
        mpc::updateProgress(
            path,
            state,
            previous_progress),
        5.0,
        kTolerance);
}

TEST(Reference, ProgressMovesForwards)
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
    state.x = 7.0;
    state.y = -2.0;

    const double previous_progress = 5.0;

    EXPECT_NEAR(
        mpc::updateProgress(
            path,
            state,
            previous_progress),
        7.0,
        kTolerance);
}

TEST(Reference, GeneratesHorizonWithNPlusOneReferences)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateReferenceHorizon(
            path,
            1.0,
            0.5,
            0.2,
            3);

    ASSERT_EQ(references.size(), 4U);

    EXPECT_NEAR(references[0].state.x, 1.0, kTolerance);
    EXPECT_NEAR(references[1].state.x, 1.1, kTolerance);
    EXPECT_NEAR(references[2].state.x, 1.2, kTolerance);
    EXPECT_NEAR(references[3].state.x, 1.3, kTolerance);
}

TEST(Reference, HorizonPositionsRemainAtGoalAfterArrival)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateReferenceHorizon(
            path,
            0.75,  // current progress
            0.5,   // linear velocity
            0.5,   // dt: each step advances 0.25 m
            3);    // returns four references

    ASSERT_EQ(references.size(), 4U);

    EXPECT_NEAR(
        references[0].state.x,
        0.75,
        kTolerance);

    EXPECT_NEAR(
        references[1].state.x,
        1.0,
        kTolerance);

    EXPECT_NEAR(
        references[2].state.x,
        1.0,
        kTolerance);

    EXPECT_NEAR(
        references[3].state.x,
        1.0,
        kTolerance);
}

TEST(Reference, HorizonVelocityBecomesZeroAfterArrival)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateReferenceHorizon(
            path,
            0.75,
            0.5,
            0.5,
            3);

    ASSERT_EQ(references.size(), 4U);

    EXPECT_NEAR(
        references[0].input.linear_velocity,
        0.5,
        kTolerance);

    EXPECT_NEAR(
        references[1].input.linear_velocity,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[2].input.linear_velocity,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[3].input.linear_velocity,
        0.0,
        kTolerance);
}

TEST(Reference, ZeroHorizonStepsReturnsCurrentReference)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateReferenceHorizon(
            path,
            2.0,
            0.5,
            0.2,
            0);

    ASSERT_EQ(references.size(), 1U);

    EXPECT_NEAR(
        references[0].state.x,
        2.0,
        kTolerance);

    EXPECT_NEAR(
        references[0].state.y,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[0].input.linear_velocity,
        0.5,
        kTolerance);
}

TEST(Reference, RejectsZeroHorizonTimeStep)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_THROW(
        mpc::generateReferenceHorizon(
            path,
            0.0,
            0.08,
            0.0,
            10),
        std::invalid_argument);
}

TEST(Reference, RejectsNegativeHorizonTimeStep)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_THROW(
        mpc::generateReferenceHorizon(
            path,
            0.0,
            0.08,
            -0.1,
            10),
        std::invalid_argument);
}

TEST(Reference, RejectsNegativeHorizonVelocity)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 10.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_THROW(
        mpc::generateReferenceHorizon(
            path,
            0.0,
            -0.08,
            0.1,
            10),
        std::invalid_argument);
}

TEST(Reference, BrakingSpeedUsesCruiseVelocityFarFromGoal)
{
    EXPECT_NEAR(
        mpc::brakingSpeed(
            10.0,
            0.08,
            0.1),
        0.08,
        kTolerance);
}

TEST(Reference, BrakingSpeedDecreasesNearGoal)
{
    const double expected =
        std::sqrt(2.0 * 0.1 * 0.01);

    EXPECT_NEAR(
        mpc::brakingSpeed(
            0.01,
            0.08,
            0.1),
        expected,
        kTolerance);
}

TEST(Reference, BrakingSpeedIsZeroAtGoal)
{
    EXPECT_NEAR(
        mpc::brakingSpeed(
            0.0,
            0.08,
            0.1),
        0.0,
        kTolerance);

    EXPECT_NEAR(
        mpc::brakingSpeed(
            -1.0,
            0.08,
            0.1),
        0.0,
        kTolerance);
}

TEST(Reference, BrakingHorizonSlowsNearGoal)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateBrakingReferenceHorizon(
            path,
            0.9,
            0.2,
            0.2,
            0.1,
            3);

    ASSERT_EQ(references.size(), 4U);

    EXPECT_LE(
        references[1].input.linear_velocity,
        references[0].input.linear_velocity);

    EXPECT_LE(
        references[2].input.linear_velocity,
        references[1].input.linear_velocity);

    EXPECT_LE(
        references[3].input.linear_velocity,
        references[2].input.linear_velocity);

    EXPECT_GE(
        references[1].state.x,
        references[0].state.x);

    EXPECT_GE(
        references[2].state.x,
        references[1].state.x);
}

TEST(Reference, RejectsInvalidBrakingParameters)
{
    EXPECT_THROW(
        mpc::brakingSpeed(
            1.0,
            -0.08,
            0.1),
        std::invalid_argument);

    EXPECT_THROW(
        mpc::brakingSpeed(
            1.0,
            0.08,
            0.0),
        std::invalid_argument);

    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    EXPECT_THROW(
        mpc::generateBrakingReferenceHorizon(
            path,
            0.0,
            0.08,
            0.1,
            0.0,
            10),
        std::invalid_argument);
}

TEST(Reference, BrakingHorizonRemainsStoppedAtGoal)
{
    mpc::State start;
    start.x = 0.0;
    start.y = 0.0;

    mpc::State goal;
    goal.x = 1.0;
    goal.y = 0.0;

    const mpc::StraightPath path =
        mpc::makeStraightPath(start, goal);

    const std::vector<mpc::Reference> references =
        mpc::generateBrakingReferenceHorizon(
            path,
            0.9,
            0.5,
            1.0,
            0.5,
            3);

    ASSERT_EQ(references.size(), 4U);

    EXPECT_NEAR(references[1].state.x, 1.0, kTolerance);
    EXPECT_NEAR(references[2].state.x, 1.0, kTolerance);
    EXPECT_NEAR(references[3].state.x, 1.0, kTolerance);

    EXPECT_NEAR(
        references[1].input.linear_velocity,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[2].input.linear_velocity,
        0.0,
        kTolerance);

    EXPECT_NEAR(
        references[3].input.linear_velocity,
        0.0,
        kTolerance);
}
