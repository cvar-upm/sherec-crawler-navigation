// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <Eigen/Core>

namespace crawler_mpc_controller::core
{

struct State
{
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct Input
{
    double linear_velocity{0.0};
    double angular_velocity{0.0};
};

struct ControlLimits
{
    double minimum_linear_velocity{-0.08};
    double maximum_linear_velocity{0.08};
    double maximum_absolute_angular_velocity{0.075};
};

struct AccelerationLimits
{
    double maximum_linear_acceleration{0.1}; // m/s^2
    double maximum_angular_acceleration{0.4}; // rad/s^2
};

struct Reference // MPC Prediction Reference
{
    State state{};
    Input input{};
};

struct ErrorState
{
    double along{0.0}; // Error along the direction of the reference state
    double lateral{0.0}; // Error perpendicular to the direction of the reference state
    double yaw{0.0}; // Error in yaw angle
};

struct LinearModel
{
    Eigen::Matrix3d A = Eigen::Matrix3d::Identity();
    // A = [1, dt * wr, 0; -dt * wr, 1, dt * vr; 0, 0, 1]
    Eigen::Matrix<double, 3, 2> B = Eigen::Matrix<double, 3, 2>::Zero();
    // B = [dt, 0; 0, 0; 0, dt]
};

} // namespace crawler_mpc_controller::core
