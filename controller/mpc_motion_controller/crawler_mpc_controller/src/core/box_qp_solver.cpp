// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <stdexcept>
#include <Eigen/Eigenvalues>

#include "crawler_mpc_controller/core/box_qp_solver.hpp"

namespace crawler_mpc_controller::core
{

namespace
{

double validateAndComputeStepSize(const CondensedCost& cost, const BoxConstraints& constraints,
    const Eigen::VectorXd& initial_guess, const ProjectedGradientOptions& options)
{
    if (cost.hessian.rows() == 0) {
        throw std::invalid_argument("QP Hessian must not be empty.");
    }
    if (cost.hessian.rows() != cost.hessian.cols()) {
        throw std::invalid_argument("QP Hessian must be square.");
    }
    if (cost.gradient.size() != cost.hessian.rows() || initial_guess.size() != cost.hessian.rows()) {
        throw std::invalid_argument("QP decision dimensions are inconsistent.");
    }
    if (!cost.hessian.allFinite() || !cost.gradient.allFinite() || !initial_guess.allFinite()
        || !std::isfinite(cost.constant)) {
        throw std::invalid_argument("QP data contains non-finite values.");
    }
    if (options.maximum_iterations == 0) {
        throw std::invalid_argument("Maximum iterations must be positive.");
    }
    if (!std::isfinite(options.tolerance) || options.tolerance <= 0.0) {
        throw std::invalid_argument("Solver tolerance must be positive and finite.");
    }
    if (!cost.hessian.isApprox(cost.hessian.transpose(), 1.0e-12)) {
        throw std::invalid_argument("QP Hessian must be symmetric.");
    }

    static_cast<void>(projectOntoBox(initial_guess, constraints));
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen_solver(cost.hessian);

    if (eigen_solver.info() != Eigen::Success) {
        throw std::runtime_error("Failed to compute Hessian eigenvalues.");
    }

    const double smallest_eigenvalue = eigen_solver.eigenvalues().minCoeff();
    const double largest_eigenvalue = eigen_solver.eigenvalues().maxCoeff();
    if (!std::isfinite(smallest_eigenvalue) || !std::isfinite(largest_eigenvalue) || smallest_eigenvalue <= 0.0) {
        throw std::invalid_argument("QP Hessian must be positive definite.");
    }

    return 1.0 / largest_eigenvalue;
}

double projectedGradientNorm(const CondensedCost& cost, const BoxConstraints& constraints,
                             const Eigen::VectorXd& decision, const double step_size)
{
    const Eigen::VectorXd gradient = cost.hessian * decision + cost.gradient;
    const Eigen::VectorXd projected = projectOntoBox(decision - step_size * gradient, constraints);

    return (decision - projected).lpNorm<Eigen::Infinity>() / step_size;
}

double objectiveValue(const CondensedCost& cost, const Eigen::VectorXd& decision)
{
    return 0.5 * decision.dot(cost.hessian * decision) + cost.gradient.dot(decision) + cost.constant;
}

} // namespace

BoxQpSolution solveProjectedGradientQp(const CondensedCost& cost, const BoxConstraints& constraints,
    const Eigen::VectorXd& initial_guess, const ProjectedGradientOptions& options)
{
    const double step_size = validateAndComputeStepSize(cost, constraints, initial_guess, options);
    Eigen::VectorXd decision = projectOntoBox(initial_guess, constraints);

    BoxQpSolution solution;
    solution.step_size = step_size;

    for (std::size_t iteration = 0; iteration < options.maximum_iterations; ++iteration) {
        const Eigen::VectorXd gradient = cost.hessian * decision + cost.gradient;
        decision = projectOntoBox(decision - step_size * gradient, constraints);
        solution.iterations = iteration + 1;
        solution.projected_gradient_norm = projectedGradientNorm(cost, constraints, decision, step_size);

        if (solution.projected_gradient_norm <= options.tolerance) {
            solution.converged = true;
            break;
        }
    }

    solution.decision = decision;
    solution.objective = objectiveValue(cost, decision);
    return solution;
}

BoxQpSolution solveFistaQp(const CondensedCost& cost, const BoxConstraints& constraints,
    const Eigen::VectorXd& initial_guess, const BoxQpOptions& options)
{
    const double step_size = validateAndComputeStepSize(cost, constraints, initial_guess, options);
    Eigen::VectorXd decision = projectOntoBox(initial_guess, constraints);
    Eigen::VectorXd momentum_point = decision;

    double momentum_scale = 1.0;

    BoxQpSolution solution;
    solution.step_size = step_size;

    for (std::size_t iteration = 0; iteration < options.maximum_iterations; ++iteration) {
        const Eigen::VectorXd gradient = cost.hessian * momentum_point + cost.gradient;
        const Eigen::VectorXd next_decision = projectOntoBox(momentum_point - step_size * gradient, constraints);

        solution.iterations = iteration + 1;

        solution.projected_gradient_norm = projectedGradientNorm(cost, constraints, next_decision, step_size);

        if (solution.projected_gradient_norm <= options.tolerance) {
            decision = next_decision;
            solution.converged = true;
            break;
        }

        double next_momentum_scale = 0.5 * (1.0 + std::sqrt(1.0 + 4.0 * momentum_scale * momentum_scale));
        double momentum_weight = (momentum_scale - 1.0) / next_momentum_scale;

        if ((momentum_point - next_decision).dot(next_decision - decision) > 0.0) {
            next_momentum_scale = 1.0;
            momentum_weight = 0.0;
        }

        momentum_point = next_decision + momentum_weight * (next_decision - decision);
        decision = next_decision;
        momentum_scale = next_momentum_scale;
    }

    solution.decision = decision;
    solution.objective = objectiveValue(cost, decision);

    return solution;
}

Eigen::VectorXd shiftControlSequenceForWarmStart(const Eigen::VectorXd& previous_decision)
{
    constexpr Eigen::Index kInputDimension = 2;
    if (previous_decision.size() == 0) {
        throw std::invalid_argument("Cannot shift an empty control sequence.");
    }
    if (previous_decision.size() % kInputDimension != 0) {
        throw std::invalid_argument("Control-sequence size must be divisible by 2.");
    }
    if (!previous_decision.allFinite()) {
        throw std::invalid_argument("Control sequence must be finite.");
    }

    const Eigen::Index horizon = previous_decision.size() / kInputDimension;
    Eigen::VectorXd shifted(previous_decision.size());

    for (Eigen::Index k = 0; k < horizon - 1; ++k) {
        shifted.segment<2>(kInputDimension * k) = previous_decision.segment<2>(kInputDimension * (k + 1));
    }

    shifted.tail<2>() = previous_decision.tail<2>();
    return shifted;
}

} // namespace crawler_mpc_controller::core
