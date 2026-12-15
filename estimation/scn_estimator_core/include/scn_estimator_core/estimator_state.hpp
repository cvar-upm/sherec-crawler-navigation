// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstddef>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace crawler_estimator
{

constexpr std::size_t kStateSize = 8;

enum StateIndex : int
{
    kXHull = 0,
    kYHull,
    kYawHull,
    kForwardVelocity,
    kYawRate,
    kGyroBiasZ,
    kHullInclination,
    kForwardAcceleration  // dv/dt [m/s^2]
};

using StateVector = Eigen::Matrix<double, kStateSize, 1>;
using StateCovariance = Eigen::Matrix<double, kStateSize, kStateSize>;

struct PlanarHullState
{
    double stamp{0.0};
    StateVector mean{StateVector::Zero()};
    StateCovariance covariance{StateCovariance::Identity()};

    double xHull() const { return mean[kXHull]; }
    double yHull() const { return mean[kYHull]; }
    double yawHull() const { return mean[kYawHull]; }
    double forwardVelocity() const { return mean[kForwardVelocity]; }
    double yawRate() const { return mean[kYawRate]; }
    double gyroBiasZ() const { return mean[kGyroBiasZ]; }
    double hullInclination() const { return mean[kHullInclination]; }
    double forwardAcceleration() const { return mean[kForwardAcceleration]; }
};

// State in world frame
struct SpatialState
{
    double stamp{0.0};
    Eigen::Vector3d position_world{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_world_body{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d linear_velocity_body{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_body{Eigen::Vector3d::Zero()};

    // nav_msgs/Odometry convention.
    Eigen::Matrix<double, 6, 6> pose_covariance{Eigen::Matrix<double, 6, 6>::Zero()};
    Eigen::Matrix<double, 6, 6> twist_covariance{Eigen::Matrix<double, 6, 6>::Zero()};
};

} // namespace crawler_estimator