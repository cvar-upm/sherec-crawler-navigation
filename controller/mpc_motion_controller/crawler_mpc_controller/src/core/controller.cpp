// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <stdexcept>
#include <vector>
#include <algorithm>

#include "crawler_mpc_controller/core/controller.hpp"
#include "crawler_mpc_controller/core/finite_horizon_lqr.hpp"
#include "crawler_mpc_controller/core/model.hpp"
#include "crawler_mpc_controller/core/incremental_lqr.hpp"
#include "crawler_mpc_controller/core/incremental_model.hpp"
#include "crawler_mpc_controller/core/box_qp_solver.hpp"
#include "crawler_mpc_controller/core/condensed_qp.hpp"

namespace crawler_mpc_controller::core
{

LqrControlResult computeLqrControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights)
{

    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive.");
    }

    if (references.size() < 2) {
        throw std::invalid_argument("Controller requires at least two reference points.");
    }

    const std::size_t horizon_steps = references.size() - 1;
    std::vector<LinearModel> models;
    models.reserve(horizon_steps);

    for (std::size_t k = 0; k < horizon_steps; ++k) {
        models.push_back(linearize(references[k], dt));
    }

    const FiniteHorizonLqrSolution solution =
        solveFiniteHorizonLqr(
            models,
            weights.state_cost,
            weights.input_cost,
            weights.terminal_cost);

    const ErrorState tracking_error = trackingError(state, references.front());

    LqrControlResult result;
    result.error << tracking_error.along, tracking_error.lateral, tracking_error.yaw;
    result.correction = -solution.gains.front() * result.error;
    result.command.linear_velocity = references.front().input.linear_velocity + result.correction(0);
    result.command.angular_velocity = references.front().input.angular_velocity + result.correction(1);

    return result;
}

Input clampInput (const Input& input, const ControlLimits& limits)
{
    if (limits.minimum_linear_velocity > limits.maximum_linear_velocity) {
        throw std::invalid_argument("Minimum linear velocity exceeds maximum.");
    }
    if (limits.maximum_absolute_angular_velocity < 0.0) {
        throw std::invalid_argument("Maximum angular velocity must be non-negative.");
    }

    Input limited;

    limited.linear_velocity = std::clamp(input.linear_velocity, limits.minimum_linear_velocity, limits.maximum_linear_velocity);
    limited.angular_velocity = std::clamp(input.angular_velocity, -limits.maximum_absolute_angular_velocity, limits.maximum_absolute_angular_velocity);

    return limited;
}

IncrementalLqrControlResult computeIncrementalLqrControl(const State& state, const std::vector<Reference>& references,
    const double dt, const IncrementalLqrWeights& weights, const Eigen::Vector2d& previous_correction)
{
    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive.");
    }

    if (references.size() < 2) {
        throw std::invalid_argument("References must contain at least two elements.");
    }

    const std::size_t horizon_steps = references.size() - 1;
    std::vector<IncrementalLinearModel> models;
    models.reserve(horizon_steps);

    for (std::size_t k = 0; k < horizon_steps; ++k) {
        const LinearModel linear_model = linearize(references[k], dt);
        models.push_back(makeIncrementalModel(linear_model));
    }

    const AugmentedStateMatrix augmented_state_cost = makeAugmentedStateCost(weights.error_cost, weights.correction_cost);
    const IncrementalLqrSolution solution = solveIncrementalFiniteHorizonLqr(models, augmented_state_cost, weights.change_cost, weights.terminal_cost);
    const ErrorState tracking_error = trackingError(state, references.front());

    IncrementalLqrControlResult result;
    result.error << tracking_error.along, tracking_error.lateral, tracking_error.yaw;
    result.previous_correction = previous_correction;

    AugmentedStateVector augmented_state = AugmentedStateVector::Zero();
    augmented_state.head<3>() = result.error;
    augmented_state.tail<2>() = previous_correction;
    result.correction_change = -solution.gains.front() * augmented_state;
    result.correction = previous_correction + result.correction_change;
    result.command.linear_velocity = references.front().input.linear_velocity + result.correction(0);
    result.command.angular_velocity = references.front().input.angular_velocity + result.correction(1);

    return result;
}

namespace
{

struct BoxMpcProblem
{
    std::size_t horizon{0U};
    Eigen::Vector3d initial_error = Eigen::Vector3d::Zero();
    CondensedCost cost;
};

BoxMpcProblem buildBoxMpcProblem(const State& state, const std::vector<Reference>& references, const double dt, const LqrWeights& weights)
{
    if (dt <= 0.0) {
        throw std::invalid_argument("Time step must be positive.");
    }
    if (references.size() < 2) {
        throw std::invalid_argument("MPC requires at least two references points.");
    }

    BoxMpcProblem problem;
    problem.horizon = references.size() - 1;

    std::vector<LinearModel> models;
    models.reserve(problem.horizon);

    for (std::size_t k = 0; k < problem.horizon; ++k) {
        models.push_back(linearize(references[k], dt));
    }

    const ErrorState tracking_error = trackingError(state, references.front());
    problem.initial_error << tracking_error.along, tracking_error.lateral, tracking_error.yaw;

    const CondensedPrediction prediction = buildCondensedPrediction(models);
    problem.cost = buildCondensedCost(prediction, problem.initial_error, weights.state_cost, weights.input_cost, weights.terminal_cost);

    return problem;
}

BoxMpcControlResult solveBoxMpcProblem(const BoxMpcProblem& problem, const std::vector<Reference>& references,
    const BoxConstraints& constraints, const Eigen::VectorXd& previous_decision, const BoxQpOptions& options)
{
    constexpr Eigen::Index kInputDimension = 2;
    const Eigen::Index decision_dimension = kInputDimension * static_cast<Eigen::Index>(problem.horizon);

    Eigen::VectorXd initial_guess;

    if (previous_decision.size() == 0) {
        initial_guess = Eigen::VectorXd::Zero(decision_dimension);
    } else {
        if (previous_decision.size() != decision_dimension) {
            throw std::invalid_argument("Previous MPC decision has incorrect dimension.");
        }
        initial_guess = shiftControlSequenceForWarmStart(previous_decision);
    }

    const BoxQpSolution qp_solution = solveFistaQp(problem.cost, constraints, initial_guess, options);

    if (qp_solution.decision.size() < kInputDimension) {
        throw std::runtime_error("QP solution does not contain a first control input.");
    }

    BoxMpcControlResult result;
    result.error = problem.initial_error;
    result.correction = qp_solution.decision.head<2>();
    result.command.linear_velocity = references.front().input.linear_velocity + result.correction(0);
    result.command.angular_velocity = references.front().input.angular_velocity + result.correction(1);
    result.initial_guess = initial_guess;
    result.qp_solution = qp_solution;

    return result;
}

} // namespace

BoxMpcControlResult computeBoxConstrainedMpcControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights, const ControlLimits& limits, const Eigen::VectorXd& previous_decision, const BoxQpOptions& options)
{
    const BoxMpcProblem problem = buildBoxMpcProblem(state, references, dt, weights);
    const BoxConstraints constraints = buildCorrectionBounds(references, problem.horizon, limits);

    return solveBoxMpcProblem(problem, references, constraints, previous_decision, options);
}

BoxMpcControlResult computeBoxConstrainedMpcControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights, const ControlLimits& limits, const AccelerationLimits& acceleration_limits,
    const Input& previous_command, const Eigen::VectorXd& previous_decision, const BoxQpOptions& options)
{
    const BoxMpcProblem problem = buildBoxMpcProblem(state, references, dt, weights);
    const BoxConstraints constraints = applyAccelerationLimits(
        buildCorrectionBounds(references, problem.horizon, limits), references, previous_command, acceleration_limits, dt);

    return solveBoxMpcProblem(problem, references, constraints, previous_decision, options);
}

} // namespace crawler_mpc_controller::core
