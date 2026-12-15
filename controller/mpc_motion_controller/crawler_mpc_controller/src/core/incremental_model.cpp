// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller/core/incremental_model.hpp"

namespace crawler_mpc_controller::core
{

IncrementalLinearModel makeIncrementalModel(const LinearModel& model) noexcept
{
    IncrementalLinearModel incremental;

    incremental.A.setZero();
    incremental.B.setZero();

    // A_aug = [A, B; 0, I]
    incremental.A.block<3, 3>(0, 0) = model.A;
    incremental.A.block<3, 2>(0, 3) = model.B;
    incremental.A.block<2, 2>(3, 3) = Eigen::Matrix2d::Identity();

    // B_aug = [B; I]
    incremental.B.block<3, 2>(0, 0) = model.B;
    incremental.B.block<2, 2>(3, 0) = Eigen::Matrix2d::Identity();

    return incremental;
}

} // namespace crawler_mpc_controller::core
