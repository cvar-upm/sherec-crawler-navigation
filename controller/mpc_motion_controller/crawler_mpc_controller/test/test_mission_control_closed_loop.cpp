// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/mission_control.hpp"
#include "crawler_mpc_controller/core/model.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kPi =
    3.14159265358979323846;

constexpr double kDt = 0.1;

constexpr std::size_t kHorizonSteps = 20U;
constexpr std::size_t kMaximumSteps = 2000U;

mpc::MissionControlParameters makeControlParameters()
{
    mpc::MissionControlParameters parameters;

    parameters.dt = kDt;
    parameters.horizon_steps = kHorizonSteps;

    parameters.tracking_weights.state_cost.setZero();
    parameters.tracking_weights.state_cost.diagonal() <<
        1.0,
        200.0,
        2.0;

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

    // Rotation must happen in place.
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

std::vector<mpc::MissionSegment> makeTwoSegmentMission()
{
    mpc::MissionSegment first_segment;

    first_segment.start.x = 0.0;
    first_segment.start.y = 0.0;

    first_segment.goal.x = 0.6;
    first_segment.goal.y = 0.0;

    first_segment.travel_direction =
        mpc::TravelDirection::Forward;

    first_segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    first_segment.cutting = false;

    mpc::MissionSegment second_segment;

    second_segment.start =
        first_segment.goal;

    second_segment.goal.x = 0.6;
    second_segment.goal.y = 0.6;

    second_segment.travel_direction =
        mpc::TravelDirection::Forward;

    second_segment.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    second_segment.cutting = true;

    return {
        first_segment,
        second_segment
    };
}

std::vector<mpc::MissionSegment>
makePassBackwardCuttingMission()
{
    mpc::State initial_pose;

    initial_pose.x = 0.0;
    initial_pose.y = 0.0;
    initial_pose.yaw = 0.0;

    // Reach this target without stopping.
    // After crossing it, cutting becomes active.
    mpc::MissionTarget pass_target;

    pass_target.pose.x = 0.3;
    pass_target.pose.y = 0.0;

    pass_target.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    pass_target.direction_after_target =
        mpc::TravelDirection::Forward;

    pass_target.cutting_after_target = true;

    // Stop here. After this target, drive backward
    // and disable cutting.
    mpc::MissionTarget forward_stop_target;

    forward_stop_target.pose.x = 0.6;
    forward_stop_target.pose.y = 0.0;

    forward_stop_target.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    forward_stop_target.direction_after_target =
        mpc::TravelDirection::Backward;

    forward_stop_target.cutting_after_target = false;

    // Reach this point by reversing.
    // After stopping, travel forward and enable cutting.
    mpc::MissionTarget backward_stop_target;

    backward_stop_target.pose.x = 0.3;
    backward_stop_target.pose.y = 0.0;

    backward_stop_target.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    backward_stop_target.direction_after_target =
        mpc::TravelDirection::Forward;

    backward_stop_target.cutting_after_target = true;

    // Final target.
    mpc::MissionTarget final_target;

    final_target.pose.x = 0.3;
    final_target.pose.y = 0.3;

    final_target.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    final_target.direction_after_target =
        mpc::TravelDirection::Forward;

    final_target.cutting_after_target = false;

    return mpc::buildMissionSegments(
        initial_pose,
        {
            pass_target,
            forward_stop_target,
            backward_stop_target,
            final_target
        });
}

} // namespace

TEST(
    MissionControlClosedLoop,
    CompletesStopRotateAndTrackMission)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const std::vector<mpc::MissionSegment> segments =
        makeTwoSegmentMission();

    mpc::State state;

    state.x = 0.0;
    state.y = 0.0;
    state.yaw = 0.0;

    mpc::Input measured_motion;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            segments,
            state,
            measured_motion.linear_velocity,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Running);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    bool observed_first_tracking = false;
    bool observed_rotation = false;
    bool observed_second_tracking = false;
    bool observed_cutting = false;

    for (std::size_t step = 0U;
         step < kMaximumSteps;
         ++step) {
        const mpc::MissionControlResult result =
            mpc::stepMissionControl(
                execution,
                state,
                measured_motion.linear_velocity,
                measured_motion.angular_velocity,
                parameters);

        ASSERT_NE(
            execution.status,
            mpc::MissionExecutionStatus::Emergency)
            << "Mission entered emergency at step "
            << step;

        if (result.qp_attempted) {
            ASSERT_TRUE(result.qp_converged)
                << "QP did not converge at step "
                << step;
        }

        if (execution.status ==
            mpc::MissionExecutionStatus::Running) {
            if (execution.active_segment_index == 0U &&
                execution.motion_mode ==
                    mpc::MissionMotionMode::Tracking) {
                observed_first_tracking = true;

                EXPECT_FALSE(
                    result.cutting_requested);
            }

            if (execution.active_segment_index == 1U &&
                execution.motion_mode ==
                    mpc::MissionMotionMode::Rotating) {
                observed_rotation = true;
            }

            if (execution.active_segment_index == 1U &&
                execution.motion_mode ==
                    mpc::MissionMotionMode::Tracking) {
                observed_second_tracking = true;
            }

            if (execution.active_segment_index == 1U &&
                result.cutting_requested) {
                observed_cutting = true;
            }
        }

        // Every command must respect the limits of its current mode.
        if (execution.status ==
                mpc::MissionExecutionStatus::Running &&
            execution.motion_mode ==
                mpc::MissionMotionMode::Rotating) {
            EXPECT_NEAR(
                result.command.linear_velocity,
                0.0,
                1.0e-12);

            EXPECT_LE(
                std::abs(
                    result.command.angular_velocity),
                parameters.rotation_limits
                    .maximum_absolute_angular_velocity +
                    1.0e-12);
        }

        if (execution.status ==
                mpc::MissionExecutionStatus::Running &&
            execution.motion_mode ==
                mpc::MissionMotionMode::Tracking) {
            EXPECT_GE(
                result.command.linear_velocity,
                parameters.tracking_limits
                    .minimum_linear_velocity -
                    1.0e-12);

            EXPECT_LE(
                result.command.linear_velocity,
                parameters.tracking_limits
                    .maximum_linear_velocity +
                    1.0e-12);

            EXPECT_LE(
                std::abs(
                    result.command.angular_velocity),
                parameters.tracking_limits
                    .maximum_absolute_angular_velocity +
                    1.0e-12);
        }

        // Ideal robot: the command is applied perfectly for one dt.
        state =
            mpc::propagate(
                state,
                result.command,
                parameters.dt);

        // At the next control cycle, the previous command is treated
        // as the measured robot velocity.
        measured_motion =
            result.command;

        if (execution.status ==
            mpc::MissionExecutionStatus::Completed) {
            break;
        }
    }

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);

    EXPECT_TRUE(observed_first_tracking);
    EXPECT_TRUE(observed_rotation);
    EXPECT_TRUE(observed_second_tracking);
    EXPECT_TRUE(observed_cutting);

    EXPECT_EQ(
        execution.active_segment_index,
        1U);

    EXPECT_NEAR(
        state.x,
        0.6,
        0.03);

    EXPECT_NEAR(
        state.y,
        0.6,
        0.03);

    EXPECT_NEAR(
        mpc::wrapAngle(
            state.yaw -
            0.5 * kPi),
        0.0,
        0.03);

    EXPECT_NEAR(
        measured_motion.linear_velocity,
        0.0,
        1.0e-8);

    EXPECT_NEAR(
        measured_motion.angular_velocity,
        0.0,
        1.0e-8);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));
}

TEST(
    MissionControlClosedLoop,
    CompletesPassBackwardAndCuttingMission)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const std::vector<mpc::MissionSegment> segments =
        makePassBackwardCuttingMission();

    ASSERT_EQ(segments.size(), 4U);

    EXPECT_EQ(
        segments[0].arrival_behavior,
        mpc::ArrivalBehavior::Pass);

    EXPECT_FALSE(segments[0].cutting);
    EXPECT_TRUE(segments[1].cutting);
    EXPECT_FALSE(segments[2].cutting);
    EXPECT_TRUE(segments[3].cutting);

    EXPECT_EQ(
        segments[2].travel_direction,
        mpc::TravelDirection::Backward);

    mpc::State state;

    state.x = 0.0;
    state.y = 0.0;
    state.yaw = 0.0;

    mpc::Input measured_motion;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            segments,
            state,
            measured_motion.linear_velocity,
            parameters.execution.supervisor);

    bool observed_pass_while_moving = false;
    bool observed_cutting_after_pass = false;
    bool observed_backward_command = false;
    bool observed_cutting_disabled_during_backward = false;
    bool observed_rotation_after_backward = false;
    bool observed_final_cutting = false;

    for (std::size_t step = 0U;
         step < kMaximumSteps;
         ++step) {
        const std::size_t segment_before_step =
            execution.active_segment_index;

        const double linear_velocity_before_step =
            measured_motion.linear_velocity;

        const mpc::MissionControlResult result =
            mpc::stepMissionControl(
                execution,
                state,
                measured_motion.linear_velocity,
                measured_motion.angular_velocity,
                parameters);

        ASSERT_NE(
            execution.status,
            mpc::MissionExecutionStatus::Emergency)
            << "Mission entered emergency at step "
            << step;

        if (result.qp_attempted) {
            ASSERT_TRUE(result.qp_converged)
                << "QP did not converge at step "
                << step;
        }

        if (execution.status ==
            mpc::MissionExecutionStatus::Running) {
            ASSERT_LT(
                execution.active_segment_index,
                segments.size());

            const bool expected_cutting =
                segments[
                    execution.active_segment_index]
                    .cutting;

            EXPECT_EQ(
                result.cutting_requested,
                expected_cutting);

            // Segment 0 is PASS. The transition to segment 1
            // must happen while the robot is still moving.
            if (segment_before_step == 0U &&
                execution.active_segment_index == 1U) {
                observed_pass_while_moving = true;

                EXPECT_GT(
                    std::abs(
                        linear_velocity_before_step),
                    parameters.execution
                        .supervisor
                        .stopped_linear_velocity_tolerance);

                EXPECT_GT(
                    result.command.linear_velocity,
                    0.0);
            }

            // Cutting must be active on segment 1.
            if (execution.active_segment_index == 1U &&
                result.cutting_requested) {
                observed_cutting_after_pass = true;
            }

            // Segment 2 is travelled backward.
            if (execution.active_segment_index == 2U) {
                EXPECT_NE(
                    execution.motion_mode,
                    mpc::MissionMotionMode::Rotating);

                if (execution.motion_mode ==
                        mpc::MissionMotionMode::Tracking &&
                    result.command.linear_velocity <
                        -1.0e-6) {
                    observed_backward_command = true;
                }

                if (!result.cutting_requested) {
                    observed_cutting_disabled_during_backward =
                        true;
                }
            }

            // After reversing, segment 3 requires a 90-degree
            // in-place rotation.
            if (execution.active_segment_index == 3U &&
                execution.motion_mode ==
                    mpc::MissionMotionMode::Rotating) {
                observed_rotation_after_backward = true;

                EXPECT_NEAR(
                    result.command.linear_velocity,
                    0.0,
                    1.0e-12);
            }

            if (execution.active_segment_index == 3U &&
                result.cutting_requested) {
                observed_final_cutting = true;
            }
        }

        state =
            mpc::propagate(
                state,
                result.command,
                parameters.dt);

        measured_motion =
            result.command;

        if (execution.status ==
            mpc::MissionExecutionStatus::Completed) {
            break;
        }
    }

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);

    EXPECT_TRUE(observed_pass_while_moving);
    EXPECT_TRUE(observed_cutting_after_pass);
    EXPECT_TRUE(observed_backward_command);

    EXPECT_TRUE(
        observed_cutting_disabled_during_backward);

    EXPECT_TRUE(observed_rotation_after_backward);
    EXPECT_TRUE(observed_final_cutting);

    EXPECT_EQ(
        execution.active_segment_index,
        3U);

    EXPECT_NEAR(
        state.x,
        0.3,
        0.03);

    EXPECT_NEAR(
        state.y,
        0.3,
        0.03);

    EXPECT_NEAR(
        mpc::wrapAngle(
            state.yaw -
            0.5 * kPi),
        0.0,
        0.03);

    EXPECT_NEAR(
        measured_motion.linear_velocity,
        0.0,
        1.0e-8);

    EXPECT_NEAR(
        measured_motion.angular_velocity,
        0.0,
        1.0e-8);

    EXPECT_FALSE(
        mpc::isCuttingRequested(execution));
}

TEST(
    MissionControlClosedLoop,
    LateralErrorConvergesBeforeEachStop)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const std::vector<mpc::MissionSegment> segments =
        makePassBackwardCuttingMission();

    constexpr double kArrivalLateralTolerance = 0.025;

    mpc::State state;

    state.x = 0.0;
    state.y = 0.08;
    state.yaw = 0.1;

    mpc::Input measured_motion;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            segments,
            state,
            measured_motion.linear_velocity,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.motion_mode,
        mpc::MissionMotionMode::Tracking);

    std::size_t completed_stops = 0U;

    for (std::size_t step = 0U;
         step < kMaximumSteps;
         ++step) {
        const std::size_t segment_before_step =
            execution.active_segment_index;

        const mpc::MissionControlResult result =
            mpc::stepMissionControl(
                execution,
                state,
                measured_motion.linear_velocity,
                measured_motion.angular_velocity,
                parameters);

        ASSERT_NE(
            execution.status,
            mpc::MissionExecutionStatus::Emergency)
            << "Mission entered emergency at step "
            << step;

        const mpc::MissionSegment& previous_segment =
            segments[segment_before_step];

        const bool segment_completed =
            execution.active_segment_index !=
                segment_before_step ||
            execution.status ==
                mpc::MissionExecutionStatus::Completed;

        if (segment_completed &&
            previous_segment.arrival_behavior ==
                mpc::ArrivalBehavior::Stop) {
            ++completed_stops;

            const mpc::SegmentGeometry geometry =
                mpc::evaluateSegmentGeometry(
                    previous_segment,
                    state);

            EXPECT_LT(
                std::abs(geometry.lateral),
                kArrivalLateralTolerance)
                << "Stop at the end of segment "
                << segment_before_step;
        }

        state =
            mpc::propagate(
                state,
                result.command,
                parameters.dt);

        measured_motion =
            result.command;

        if (execution.status ==
            mpc::MissionExecutionStatus::Completed) {
            break;
        }
    }

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);

    EXPECT_EQ(
        completed_stops,
        3U);
}

TEST(
    MissionControlClosedLoop,
    CommandChangesRespectAccelerationLimits)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    const std::vector<mpc::MissionSegment> segments =
        makePassBackwardCuttingMission();

    const double maximum_linear_step =
        parameters.acceleration_limits
            .maximum_linear_acceleration *
        parameters.dt;

    const double maximum_angular_step =
        parameters.acceleration_limits
            .maximum_angular_acceleration *
        parameters.dt;

    mpc::State state;

    state.x = 0.0;
    state.y = 0.08;
    state.yaw = 0.1;

    mpc::Input measured_motion;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            segments,
            state,
            measured_motion.linear_velocity,
            parameters.execution.supervisor);

    mpc::Input previous_command;

    for (std::size_t step = 0U;
         step < kMaximumSteps;
         ++step) {
        const mpc::MissionControlResult result =
            mpc::stepMissionControl(
                execution,
                state,
                measured_motion.linear_velocity,
                measured_motion.angular_velocity,
                parameters);

        ASSERT_NE(
            execution.status,
            mpc::MissionExecutionStatus::Emergency)
            << "Mission entered emergency at step "
            << step;

        if (execution.status ==
            mpc::MissionExecutionStatus::Running) {
            EXPECT_LE(
                std::abs(
                    result.command.linear_velocity -
                    previous_command.linear_velocity),
                maximum_linear_step + 1.0e-12)
                << "step "
                << step;

            EXPECT_LE(
                std::abs(
                    result.command.angular_velocity -
                    previous_command.angular_velocity),
                maximum_angular_step + 1.0e-12)
                << "step "
                << step;
        }

        previous_command =
            result.command;

        state =
            mpc::propagate(
                state,
                result.command,
                parameters.dt);

        measured_motion =
            result.command;

        if (execution.status ==
            mpc::MissionExecutionStatus::Completed) {
            break;
        }
    }

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);
}

TEST(
    MissionControlClosedLoop,
    SharpPassCornerStopsAtCornerBeforeRotating)
{
    const mpc::MissionControlParameters parameters =
        makeControlParameters();

    mpc::State initial_pose;

    mpc::MissionTarget corner_target;

    corner_target.pose.x = 1.0;
    corner_target.pose.y = 0.0;

    corner_target.arrival_behavior =
        mpc::ArrivalBehavior::Pass;

    mpc::MissionTarget final_target;

    final_target.pose.x = 1.0;
    final_target.pose.y = 1.0;

    final_target.arrival_behavior =
        mpc::ArrivalBehavior::Stop;

    const std::vector<mpc::MissionSegment> segments =
        mpc::buildMissionSegments(
            initial_pose,
            {
                corner_target,
                final_target
            });

    mpc::State state =
        initial_pose;

    mpc::Input measured_motion;

    mpc::MissionExecutionState execution =
        mpc::startMissionExecution(
            segments,
            state,
            measured_motion.linear_velocity,
            parameters.execution.supervisor);

    ASSERT_EQ(
        execution.segments[0].arrival_behavior,
        mpc::ArrivalBehavior::Stop);

    bool observed_rotation = false;

    for (std::size_t step = 0U;
         step < kMaximumSteps;
         ++step) {
        const mpc::MissionMotionMode mode_before_step =
            execution.motion_mode;

        const mpc::MissionControlResult result =
            mpc::stepMissionControl(
                execution,
                state,
                measured_motion.linear_velocity,
                measured_motion.angular_velocity,
                parameters);

        ASSERT_NE(
            execution.status,
            mpc::MissionExecutionStatus::Emergency)
            << "Mission entered emergency at step "
            << step;

        EXPECT_NE(
            execution.motion_mode,
            mpc::MissionMotionMode::WaitingForStop)
            << "step "
            << step;

        if (mode_before_step !=
                mpc::MissionMotionMode::Rotating &&
            execution.motion_mode ==
                mpc::MissionMotionMode::Rotating) {
            observed_rotation = true;

            EXPECT_LT(
                std::hypot(
                    state.x - corner_target.pose.x,
                    state.y - corner_target.pose.y),
                parameters.execution.arrival_tolerance);
        }

        state =
            mpc::propagate(
                state,
                result.command,
                parameters.dt);

        measured_motion =
            result.command;

        if (execution.status ==
            mpc::MissionExecutionStatus::Completed) {
            break;
        }
    }

    EXPECT_EQ(
        execution.status,
        mpc::MissionExecutionStatus::Completed);

    EXPECT_TRUE(observed_rotation);
}
