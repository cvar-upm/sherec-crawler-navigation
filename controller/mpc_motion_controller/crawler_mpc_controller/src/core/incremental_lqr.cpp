// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller/core/incremental_lqr.hpp"

#include <stdexcept>
#include <Eigen/Cholesky>

namespace crawler_mpc_controller::core
{

AugmentedStateMatrix makeAugmentedStateCost(const Eigen::Matrix3d& error_cost, const Eigen::Matrix2d& correction_cost) noexcept
{
    AugmentedStateMatrix augmented_cost = AugmentedStateMatrix::Zero();
    augmented_cost.block<3, 3>(0, 0) = error_cost;
    augmented_cost.block<2, 2>(3, 3) = correction_cost;
    return augmented_cost;
}

IncrementalRiccatiResult incrementalRiccatiStep(
    const IncrementalLinearModel& model,
    const AugmentedStateMatrix& augmented_state_cost,
    const Eigen::Matrix2d& change_cost,
    const AugmentedStateMatrix& next_cost)
{
    const Eigen::Matrix2d control_cost = change_cost + model.B.transpose() * next_cost * model.B;
    Eigen::LDLT<Eigen::Matrix2d> decomposition(control_cost);

    if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
        throw std::runtime_error("Incremental Riccati control-cost matrix is not positive definite");
    }

    const Eigen::Matrix<double, 2, 5> right_hand_side = model.B.transpose() * next_cost * model.A;
    IncrementalRiccatiResult result;

    result.gain = decomposition.solve(right_hand_side);

    if (decomposition.info() != Eigen::Success || !result.gain.allFinite()) {
        throw std::runtime_error("Incremental Riccati gain computation failed.");
    }

    result.cost_to_go = augmented_state_cost + model.A.transpose() * next_cost * model.A -
        model.A.transpose() * next_cost * model.B * result.gain;
    result.cost_to_go = 0.5 * (result.cost_to_go + result.cost_to_go.transpose()).eval();

    return result;
}

IncrementalLqrSolution solveIncrementalFiniteHorizonLqr(const std::vector<IncrementalLinearModel>& models,
    const AugmentedStateMatrix& augmented_state_cost, const Eigen::Matrix2d& change_cost, const AugmentedStateMatrix& terminal_cost)
{
    const std::size_t horizon_steps = models.size();
    IncrementalLqrSolution solution;
    solution.gains.resize(horizon_steps);
    solution.costs_to_go.resize(horizon_steps + 1);
    solution.costs_to_go[horizon_steps] = terminal_cost;

    for (std::size_t reverse_index = horizon_steps; reverse_index > 0; --reverse_index) {
        const std::size_t k = reverse_index - 1;
        const IncrementalRiccatiResult step = incrementalRiccatiStep(models[k], augmented_state_cost, change_cost, solution.costs_to_go[k + 1]);
        solution.gains[k] = step.gain;
        solution.costs_to_go[k] = step.cost_to_go;
    }

    return solution;
}

} // namespace crawler_mpc_controller::core
