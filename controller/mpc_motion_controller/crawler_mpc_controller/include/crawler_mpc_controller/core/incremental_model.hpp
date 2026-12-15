// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>

#include <crawler_mpc_controller/core/types.hpp>

namespace crawler_mpc_controller::core
{

using AugmentedStateVector = Eigen::Matrix<double, 5, 1>;
using AugmentedStateMatrix = Eigen::Matrix<double, 5, 5>;
using AugmentedInputMatrix = Eigen::Matrix<double, 5, 2>;

struct IncrementalLinearModel
{
    AugmentedStateMatrix A = AugmentedStateMatrix::Identity();
    AugmentedInputMatrix B = AugmentedInputMatrix::Zero();
};

IncrementalLinearModel makeIncrementalModel(const LinearModel& model) noexcept;

} // namespace crawler_mpc_controller::core
