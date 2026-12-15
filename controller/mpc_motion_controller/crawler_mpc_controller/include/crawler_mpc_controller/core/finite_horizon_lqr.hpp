// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>
#include <vector>
#include "crawler_mpc_controller/core/types.hpp"

namespace crawler_mpc_controller::core
{

using FeedbackGain = Eigen::Matrix<double, 2, 3>;

struct RiccatiResult
{
    FeedbackGain gain = FeedbackGain::Zero();
    Eigen::Matrix3d cost_to_go = Eigen::Matrix3d::Zero();
};

struct FiniteHorizonLqrSolution
{
    std::vector<FeedbackGain> gains;
    std::vector<Eigen::Matrix3d> costs_to_go;
};

RiccatiResult riccatiStep(const LinearModel& model, const Eigen::Matrix3d& state_cost,
    const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& next_cost_to_go);

FiniteHorizonLqrSolution solveFiniteHorizonLqr(const std::vector<LinearModel>& models,
    const Eigen::Matrix3d& state_cost, const Eigen::Matrix2d& input_cost, const Eigen::Matrix3d& terminal_cost);

} // namespace crawler_mpc_controller::core