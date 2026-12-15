// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>
#include <Eigen/Core>

#include "crawler_mpc_controller/core/incremental_model.hpp"

namespace crawler_mpc_controller::core
{

using IncrementalFeedbackGain = Eigen::Matrix<double, 2, 5>;

struct IncrementalRiccatiResult
{
    IncrementalFeedbackGain gain = IncrementalFeedbackGain::Zero();
    AugmentedStateMatrix cost_to_go = AugmentedStateMatrix::Zero();
};

struct IncrementalLqrSolution
{
    std::vector<IncrementalFeedbackGain> gains;
    std::vector<AugmentedStateMatrix> costs_to_go;
};

AugmentedStateMatrix makeAugmentedStateCost(const Eigen::Matrix3d& error_cost, const Eigen::Matrix2d& correction_cost) noexcept;

IncrementalRiccatiResult incrementalRiccatiStep(const IncrementalLinearModel& model, const AugmentedStateMatrix& augmented_state_cost,
    const Eigen::Matrix2d& change_cost, const AugmentedStateMatrix& next_cost);

IncrementalLqrSolution solveIncrementalFiniteHorizonLqr(
    const std::vector<IncrementalLinearModel>& models,
    const AugmentedStateMatrix& augmented_state_cost,
    const Eigen::Matrix2d& change_cost,
    const AugmentedStateMatrix& terminal_cost);

} //namespace crawler_mpc_controller::core
