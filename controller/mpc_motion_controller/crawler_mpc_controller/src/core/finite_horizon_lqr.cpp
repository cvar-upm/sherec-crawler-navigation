// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_mpc_controller/core/finite_horizon_lqr.hpp"
#include <stdexcept>
#include <Eigen/Cholesky>

namespace crawler_mpc_controller::core
{

RiccatiResult riccatiStep(const LinearModel& model, const Eigen::Matrix3d& state_cost,
    const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& next_cost)
{
    const Eigen::Matrix2d control_cost = input_cost + model.B.transpose() * next_cost * model.B;
    Eigen::LDLT<Eigen::Matrix2d> decomposition(control_cost);

    if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
        throw std::runtime_error("Riccati control-cost matrix is not positive definite.");
    }

    const Eigen::Matrix<double, 2, 3> right_hand_side = model.B.transpose() * next_cost * model.A;
    RiccatiResult result;
    result.gain = decomposition.solve(right_hand_side);

    if (decomposition.info() != Eigen::Success || !result.gain.allFinite()) {
        throw std::runtime_error("Riccati gain computation failed.");
    }

    result.cost_to_go = state_cost + model.A.transpose() * next_cost * model.A -
        model.A.transpose() * next_cost * model.B * result.gain;

    // Remove tiny floating-point asymmetry.
    result.cost_to_go = 0.5 * (result.cost_to_go + result.cost_to_go.transpose().eval());

    return result;
}

FiniteHorizonLqrSolution solveFiniteHorizonLqr(const std::vector<LinearModel>& models,
    const Eigen::Matrix3d& state_cost, const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& terminal_cost)
{
    const std::size_t horizon_steps = models.size();
    FiniteHorizonLqrSolution solution;
    solution.gains.resize(horizon_steps);
    solution.costs_to_go.resize(horizon_steps + 1);
    solution.costs_to_go[horizon_steps] = terminal_cost;

    for (std::size_t reverse_index = horizon_steps; reverse_index > 0; --reverse_index) {
        const std::size_t k = reverse_index - 1;
        const RiccatiResult step = riccatiStep(models[k], state_cost, input_cost, solution.costs_to_go[k + 1]);
        solution.gains[k] = step.gain;
        solution.costs_to_go[k] = step.cost_to_go;
    }

    return solution;
}

} // namespace crawler_mpc_controller::core
