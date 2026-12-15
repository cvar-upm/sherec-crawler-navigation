// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include "crawler_mpc_controller/core/incremental_model.hpp"

namespace mpc = crawler_mpc_controller::core;

namespace
{

constexpr double kTolerance = 1.0e-12;

mpc::LinearModel makeTestModel()
{
    mpc::LinearModel model;

    model.A <<
        1.0, 0.1, 0.2,
        0.0, 1.0, 0.3,
        0.0, 0.0, 1.0;

    model.B <<
        0.1, 0.0,
        0.0, 0.2,
        0.0, 0.1;

    return model;
}

static_assert(mpc::AugmentedStateMatrix::RowsAtCompileTime == 5);
static_assert(mpc::AugmentedStateMatrix::ColsAtCompileTime == 5);
static_assert(mpc::AugmentedInputMatrix::RowsAtCompileTime == 5);
static_assert(mpc::AugmentedInputMatrix::ColsAtCompileTime == 2);

} // namespace

TEST(IncrementalModel, ContainsOriginalModelBlocks)
{
    const mpc::LinearModel model = makeTestModel();

    const mpc::IncrementalLinearModel incremental = mpc::makeIncrementalModel(model);

    EXPECT_TRUE((
        incremental.A.block<3, 3>(0, 0).isApprox(
            model.A,
            kTolerance)));

    EXPECT_TRUE((
        incremental.A.block<3, 2>(0, 3).isApprox(
            model.B,
            kTolerance)));

    EXPECT_TRUE((
        incremental.A.block<2, 3>(3, 0).isApprox(
            Eigen::Matrix<double, 2, 3>::Zero(),
            kTolerance)));

    EXPECT_TRUE((
        incremental.A.block<2, 2>(3, 3).isApprox(
            Eigen::Matrix2d::Identity(),
            kTolerance)));
}

TEST(IncrementalModel, ContainsOriginalAndIdentityInputBlocks)
{
    const mpc::LinearModel model =
        makeTestModel();

    const mpc::IncrementalLinearModel incremental =
        mpc::makeIncrementalModel(model);

    EXPECT_TRUE((
        incremental.B.block<3, 2>(0, 0).isApprox(
            model.B,
            kTolerance)));

    EXPECT_TRUE((
        incremental.B.block<2, 2>(3, 0).isApprox(
            Eigen::Matrix2d::Identity(),
            kTolerance)));
}

TEST(IncrementalModel, PropagationMatchesDirectCalculation)
{
    const mpc::LinearModel model =
        makeTestModel();

    const mpc::IncrementalLinearModel incremental =
        mpc::makeIncrementalModel(model);

    Eigen::Vector3d error;
    error <<
        0.1,
        -0.2,
        0.05;

    Eigen::Vector2d previous_correction;
    previous_correction <<
        0.02,
        -0.03;

    Eigen::Vector2d correction_change;
    correction_change <<
        0.01,
        0.02;

    mpc::AugmentedStateVector augmented_state;

    augmented_state.head<3>() =
        error;

    augmented_state.tail<2>() =
        previous_correction;

    const mpc::AugmentedStateVector next_state =
        incremental.A * augmented_state +
        incremental.B * correction_change;

    const Eigen::Vector2d expected_correction =
        previous_correction +
        correction_change;

    const Eigen::Vector3d expected_error =
        model.A * error +
        model.B * expected_correction;

    EXPECT_TRUE((
        next_state.head<3>().isApprox(
            expected_error,
            kTolerance)));

    EXPECT_TRUE((
        next_state.tail<2>().isApprox(
            expected_correction,
            kTolerance)));
}

TEST(IncrementalModel, ZeroChangeKeepsPreviousCorrection)
{
    const mpc::LinearModel model =
        makeTestModel();

    const mpc::IncrementalLinearModel incremental =
        mpc::makeIncrementalModel(model);

    mpc::AugmentedStateVector augmented_state =
        mpc::AugmentedStateVector::Zero();

    augmented_state.tail<2>() <<
        0.02,
        -0.03;

    const Eigen::Vector2d zero_change =
        Eigen::Vector2d::Zero();

    const mpc::AugmentedStateVector next_state =
        incremental.A * augmented_state +
        incremental.B * zero_change;

    EXPECT_TRUE((
        next_state.tail<2>().isApprox(
            augmented_state.tail<2>(),
            kTolerance)));

    EXPECT_TRUE((
        next_state.head<3>().isApprox(
            model.B *
                augmented_state.tail<2>(),
            kTolerance)));
}
