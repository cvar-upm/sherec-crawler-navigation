// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <vector>
#include <Eigen/Core>

#include "crawler_mpc_controller/core/types.hpp"
#include "crawler_mpc_controller/core/incremental_model.hpp"
#include "crawler_mpc_controller/core/box_qp_solver.hpp"

namespace crawler_mpc_controller::core
{

struct LqrWeights
{
    Eigen::Matrix3d state_cost = Eigen::Matrix3d::Identity();
    Eigen::Matrix2d input_cost = Eigen::Matrix2d::Identity();
    Eigen::Matrix3d terminal_cost = Eigen::Matrix3d::Identity();
};

struct LqrControlResult
{
    Input command{};

    // For debugging purposes
    Eigen::Vector3d error = Eigen::Vector3d::Zero();
    Eigen::Vector2d correction = Eigen::Vector2d::Zero();
};

struct IncrementalLqrWeights
{
    Eigen::Matrix3d error_cost = Eigen::Matrix3d::Identity();
    Eigen::Matrix2d correction_cost = Eigen::Matrix2d::Identity();
    Eigen::Matrix2d change_cost = Eigen::Matrix2d::Identity();

    AugmentedStateMatrix terminal_cost = AugmentedStateMatrix::Identity();
};

struct IncrementalLqrControlResult
{
    Input command{};
    Eigen::Vector3d error = Eigen::Vector3d::Zero();
    Eigen::Vector2d previous_correction = Eigen::Vector2d::Zero();
    Eigen::Vector2d correction_change = Eigen::Vector2d::Zero();
    Eigen::Vector2d correction = Eigen::Vector2d::Zero();
};

struct BoxMpcControlResult
{
    Input command{};

    Eigen::Vector3d error = Eigen::Vector3d::Zero();
    Eigen::Vector2d correction = Eigen::Vector2d::Zero();
    Eigen::VectorXd initial_guess;

    BoxQpSolution qp_solution;
};

LqrControlResult computeLqrControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights);

Input clampInput(const Input& input, const ControlLimits& limits);

IncrementalLqrControlResult computeIncrementalLqrControl(const State& state, const std::vector<Reference>& references, double dt,
    const IncrementalLqrWeights& weights, const Eigen::Vector2d& previous_correction);

BoxMpcControlResult computeBoxConstrainedMpcControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights, const ControlLimits& limits, const Eigen::VectorXd& previous_decision, const BoxQpOptions& options = {});

// Same as above, with every predicted command limited by acceleration relative to the previous command.
BoxMpcControlResult computeBoxConstrainedMpcControl(const State& state, const std::vector<Reference>& references,
    double dt, const LqrWeights& weights, const ControlLimits& limits, const AccelerationLimits& acceleration_limits,
    const Input& previous_command, const Eigen::VectorXd& previous_decision, const BoxQpOptions& options = {});

} // namespace crawler_mpc_controller::core
