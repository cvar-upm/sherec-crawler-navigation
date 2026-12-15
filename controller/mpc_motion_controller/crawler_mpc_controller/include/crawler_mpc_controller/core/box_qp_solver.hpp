// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>
#include <Eigen/Core>

#include "crawler_mpc_controller/core/condensed_qp.hpp"

namespace crawler_mpc_controller::core
{

struct BoxQpOptions
{
    std::size_t maximum_iterations{1000};
    double tolerance{1.0e-8};
};

using ProjectedGradientOptions = BoxQpOptions; // For name consistency

struct BoxQpSolution
{
    Eigen::VectorXd decision;

    double objective{0.0};
    double projected_gradient_norm{0.0};
    double step_size{0.0};

    std::size_t iterations{0};
    bool converged{false};
};

BoxQpSolution solveProjectedGradientQp(const CondensedCost& cost, const BoxConstraints& constraints,
    const Eigen::VectorXd& initial_guess, const BoxQpOptions& options = {});

BoxQpSolution solveFistaQp(const CondensedCost& cost, const BoxConstraints& constraints,
    const Eigen::VectorXd& initial_guess, const BoxQpOptions& options = {});

Eigen::VectorXd shiftControlSequenceForWarmStart(const Eigen::VectorXd& previous_decision);

} // namespace crawler_mpc_controller::core
