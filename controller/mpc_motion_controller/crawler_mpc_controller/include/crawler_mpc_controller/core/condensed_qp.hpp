// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>
#include <cstddef>
#include <Eigen/Core>

#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

struct CondensedPrediction
{
    Eigen::MatrixXd phi;
    Eigen::MatrixXd gamma;
};

struct CondensedCost
{
    Eigen::MatrixXd hessian;
    Eigen::VectorXd gradient;
    double constant{0.0};
};

struct UnconstrainedQpSolution
{
    Eigen::VectorXd decision; // U* = - H^-1 * g
    double objective{0.0};
};

struct BoxConstraints
{
    Eigen::VectorXd lower;
    Eigen::VectorXd upper;
};

CondensedPrediction buildCondensedPrediction(const std::vector<LinearModel>& models);

CondensedCost buildCondensedCost(const CondensedPrediction& prediction, const Eigen::Vector3d& initial_error,
    const Eigen::Matrix3d& state_cost, const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& terminal_cost);

UnconstrainedQpSolution solveUnconstrainedQp(const CondensedCost& cost);

BoxConstraints buildCorrectionBounds(const std::vector<Reference>& references, std::size_t horizon, const ControlLimits& limits);

// Limit step k to previous_command +/- acceleration * (k + 1) * dt.
BoxConstraints applyAccelerationLimits(const BoxConstraints& bounds, const std::vector<Reference>& references,
    const Input& previous_command, const AccelerationLimits& limits, double dt);

Eigen::VectorXd projectOntoBox(const Eigen::VectorXd& decision, const BoxConstraints& constraints);

} // namespace crawler_mpc_controller::core
