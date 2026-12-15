// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Cholesky>

#include "crawler_mpc_controller/core/condensed_qp.hpp"

namespace crawler_mpc_controller::core
{

CondensedPrediction buildCondensedPrediction(const std::vector<LinearModel>& models)
{
    constexpr Eigen::Index kStateDimension = 3;
    constexpr Eigen::Index kInputDimension = 2;

    const Eigen::Index horizon = static_cast<Eigen::Index>(models.size());

    CondensedPrediction prediction;

    // E = phi * e0 + gamma * u
    prediction.phi = Eigen::MatrixXd::Zero(kStateDimension * horizon, kStateDimension);
    prediction.gamma = Eigen::MatrixXd::Zero(kStateDimension * horizon, kInputDimension * horizon);

    for (Eigen::Index i = 0; i < horizon; ++i)
    {
        const Eigen::Index row = kStateDimension * i;

        // State transition matrix
        if (i == 0){
            prediction.phi.block<3, 3>(row, 0) = models[i].A;

        } else {
            prediction.phi.block<3, 3>(row, 0) = models[i].A * prediction.phi.block<3, 3>(row - kStateDimension, 0);
        }

        // Input matrix
        for (Eigen::Index j = 0; j < i; ++j) {
            prediction.gamma.block<3, 2>(row, kInputDimension * j) = models[i].A * prediction.gamma.block<3, 2>(row - kStateDimension, kInputDimension * j);
        }

        // Input matrix for current time step
        prediction.gamma.block<3, 2>(row, kInputDimension * i) = models[i].B;
    }

    return prediction;
}

CondensedCost buildCondensedCost(const CondensedPrediction& prediction, const Eigen::Vector3d& initial_error,
    const Eigen::Matrix3d& state_cost, const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& terminal_cost)
{
    constexpr Eigen::Index kStateDimension = 3;
    constexpr Eigen::Index kInputDimension = 2;

    if (prediction.gamma.cols() % kInputDimension != 0)
    {
        throw std::invalid_argument("Gamma column count is not divisible by input dimension.");
    }

    const Eigen::Index horizon = prediction.gamma.cols() / kInputDimension;

    if (horizon == 0)
    {
        throw std::invalid_argument("Condensed cost requires a non-empty horizon.");
    }

    const Eigen::Index stacked_state_dimension = kStateDimension * horizon;
    const Eigen::Index stacked_input_dimension = kInputDimension * horizon;

    if (prediction.phi.rows() != stacked_state_dimension || prediction.phi.cols() != kStateDimension || prediction.gamma.rows() != stacked_state_dimension) {
        throw std::invalid_argument("Condensed prediction dimensions are inconsistent.");
    }

    Eigen::MatrixXd stacked_state_cost = Eigen::MatrixXd::Zero(stacked_state_dimension, stacked_state_dimension);
    Eigen::MatrixXd stacked_input_cost = Eigen::MatrixXd::Zero(stacked_input_dimension, stacked_input_dimension);

    for (Eigen::Index k = 0; k < horizon; ++k)
    {
        if (k == horizon - 1) {
            stacked_state_cost.block<3, 3>(kStateDimension * k, kStateDimension * k) = terminal_cost;
        } else {
            stacked_state_cost.block<3, 3>(kStateDimension * k, kStateDimension * k) = state_cost;
        }
        stacked_input_cost.block<2, 2>(kInputDimension * k, kInputDimension * k) = input_cost;
    }

    const Eigen::VectorXd free_response = prediction.phi * initial_error;

    CondensedCost cost;
    cost.hessian = 2.0 * (prediction.gamma.transpose() * stacked_state_cost * prediction.gamma + stacked_input_cost);
    cost.hessian = 0.5 * (cost.hessian + cost.hessian.transpose().eval());
    cost.gradient = 2.0 * prediction.gamma.transpose() * stacked_state_cost * free_response;
    cost.constant = initial_error.dot(state_cost * initial_error) + free_response.dot(stacked_state_cost * free_response);

    return cost;
}

UnconstrainedQpSolution solveUnconstrainedQp(const CondensedCost& cost)
{
    if (cost.hessian.rows() == 0) {
        throw std::invalid_argument("QP Hessian must not be empty.");
    }
    if (cost.hessian.rows() != cost.hessian.cols()) {
        throw std::invalid_argument("QP Hessian must be square.");
    }
    if (cost.gradient.size() != cost.hessian.rows()) {
        throw std::invalid_argument("QP gradient dimension does not match Hessian.");
    }
    if (!cost.hessian.allFinite() || !cost.gradient.allFinite() || !std::isfinite(cost.constant)) {
        throw std::invalid_argument("QP cost contains non-finite values.");
    }

    Eigen::LDLT<Eigen::MatrixXd> decomposition(cost.hessian);

    if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
        throw std::runtime_error("QP Hessian is not positive definite.");
    }

    UnconstrainedQpSolution solution;
    solution.decision = decomposition.solve(-cost.gradient);

    if (decomposition.info() != Eigen::Success || !solution.decision.allFinite()) {
        throw std::runtime_error("Unconstrained QP solve failed.");
    }

    solution.objective = 0.5 * solution.decision.dot(cost.hessian * solution.decision) + cost.gradient.dot(solution.decision) + cost.constant;

    return solution;
}

BoxConstraints buildCorrectionBounds(const std::vector<Reference>& references, std::size_t horizon, const ControlLimits& limits)
{
    constexpr Eigen::Index kInputDimension = 2;

    if (horizon == 0) {
        throw std::invalid_argument("Correction bounds require a non-empty horizon.");
    }
    if (references.size() < horizon) {
        throw std::invalid_argument("Not enough references for correction bounds.");
    }
    if (!std::isfinite(limits.minimum_linear_velocity) || !std::isfinite(limits.maximum_linear_velocity) || !std::isfinite(limits.maximum_absolute_angular_velocity)) {
        throw std::invalid_argument("Invalid control limits.");
    }
    if (limits.minimum_linear_velocity > limits.maximum_linear_velocity) {
        throw std::invalid_argument("Minimum linear velocity exceeds maximum.");
    }
    if (limits.maximum_absolute_angular_velocity < 0.0) {
        throw std::invalid_argument("Maximum angular velocity must be non-negative.");
    }

    const Eigen::Index decision_dimension = kInputDimension * static_cast<Eigen::Index>(horizon);
    BoxConstraints constraints;
    constraints.lower = Eigen::VectorXd::Zero(decision_dimension);
    constraints.upper = Eigen::VectorXd::Zero(decision_dimension);

    for (std::size_t k = 0; k < horizon; ++k) {
        const Eigen::Index offset = kInputDimension * static_cast<Eigen::Index>(k);
        const Input& reference_input = references[k].input;

        constraints.lower(offset) = limits.minimum_linear_velocity - reference_input.linear_velocity;
        constraints.upper(offset) = limits.maximum_linear_velocity - reference_input.linear_velocity;
        constraints.lower(offset + 1) = -limits.maximum_absolute_angular_velocity - reference_input.angular_velocity;
        constraints.upper(offset + 1) = limits.maximum_absolute_angular_velocity - reference_input.angular_velocity;
    }

    return constraints;
}

BoxConstraints applyAccelerationLimits(const BoxConstraints& bounds, const std::vector<Reference>& references,
    const Input& previous_command, const AccelerationLimits& limits, const double dt)
{
    constexpr Eigen::Index kInputDimension = 2;

    if (bounds.lower.size() != bounds.upper.size() || bounds.lower.size() % kInputDimension != 0) {
        throw std::invalid_argument("Correction bounds have inconsistent dimensions.");
    }
    if (references.size() < static_cast<std::size_t>(bounds.lower.size() / kInputDimension)) {
        throw std::invalid_argument("Not enough references for acceleration limits.");
    }
    if (!std::isfinite(limits.maximum_linear_acceleration) || limits.maximum_linear_acceleration <= 0.0 ||
        !std::isfinite(limits.maximum_angular_acceleration) || limits.maximum_angular_acceleration <= 0.0) {
        throw std::invalid_argument("Acceleration limits must be finite and positive.");
    }
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Time step must be finite and positive.");
    }
    if (!std::isfinite(previous_command.linear_velocity) || !std::isfinite(previous_command.angular_velocity)) {
        throw std::invalid_argument("Previous command must be finite.");
    }

    const double previous[kInputDimension] = {previous_command.linear_velocity, previous_command.angular_velocity};
    const double acceleration[kInputDimension] = {limits.maximum_linear_acceleration, limits.maximum_angular_acceleration};

    BoxConstraints limited = bounds;

    for (Eigen::Index k = 0; k < bounds.lower.size() / kInputDimension; ++k) {
        const Input& reference_input = references[static_cast<std::size_t>(k)].input;
        const double reference[kInputDimension] = {reference_input.linear_velocity, reference_input.angular_velocity};

        for (Eigen::Index j = 0; j < kInputDimension; ++j) {
            const Eigen::Index i = kInputDimension * k + j;
            const double absolute_lower = reference[j] + bounds.lower(i);
            const double absolute_upper = reference[j] + bounds.upper(i);

            // A previous command outside the current limits (e.g. after a mode change) is pulled inside first.
            const double center = std::clamp(previous[j], absolute_lower, absolute_upper);
            const double reach = acceleration[j] * static_cast<double>(k + 1) * dt;

            limited.lower(i) = std::max(absolute_lower, center - reach) - reference[j];
            limited.upper(i) = std::min(absolute_upper, center + reach) - reference[j];
        }
    }

    return limited;
}

Eigen::VectorXd projectOntoBox(const Eigen::VectorXd& decision, const BoxConstraints& constraints)
{
    if (decision.size() == 0) {
        throw std::invalid_argument("Cannot project an empty decision vector.");
    }
    if (constraints.lower.size() != decision.size() || constraints.upper.size() != decision.size()) {
        throw std::invalid_argument("Box-constraints dimensions do not match decision.");
    }
    if (!decision.allFinite() || !constraints.lower.allFinite() || !constraints.upper.allFinite()) {
        throw std::invalid_argument("Box projection contains non-finite values.");
    }
    if ((constraints.lower.array() > constraints.upper.array()).any()) {
        throw std::invalid_argument("Box lower bound exceeds upper bound.");
    }

    return decision.cwiseMax(constraints.lower).cwiseMin(constraints.upper);
}

} //namespace crawler_mpc_controller::core
