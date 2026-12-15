// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "crawler_estimator_core/estimator_state.hpp"

namespace crawler_estimator
{

struct HullReference
{
    Eigen::Vector3d origin_world{Eigen::Vector3d::Zero()};
    double heading{0.0}; // [rad] hull frame yaw in the world frame
};

inline Eigen::Matrix3d worldFromHullRotation(double heading, double inclination)
{
    // World from Hull (Hull to World)
    return (Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()) * 
          Eigen::AngleAxisd(inclination, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

inline Eigen::Matrix3d hullFromBodyRotation(double yaw_hull)
{
    // Hull from Body (Body to Hull)
    return Eigen::AngleAxisd(yaw_hull, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

inline SpatialState toSpatialState(const PlanarHullState& state, const HullReference& hull)
{
    SpatialState result;
    result.stamp = state.stamp;

    const Eigen::Matrix3d R_WH = worldFromHullRotation(hull.heading, state.hullInclination());
    const Eigen::Matrix3d R_HB = hullFromBodyRotation(state.yawHull());
    const Eigen::Vector3d p_H(state.xHull(), state.yHull(), 0.0);

    result.position_world = hull.origin_world + R_WH * p_H;
    result.orientation_world_body = Eigen::Quaterniond(R_WH * R_HB);
    result.linear_velocity_body = Eigen::Vector3d(state.forwardVelocity(), 0.0, 0.0);
    result.angular_velocity_body = Eigen::Vector3d(0.0, 0.0, state.yawRate());

    // Pose covariance J P J^T (first order).
    Eigen::Matrix<double, 6, kStateSize> J = Eigen::Matrix<double, 6, kStateSize>::Zero();
    J.block<3, 1>(0, kXHull) = R_WH.col(0);
    J.block<3, 1>(0, kYHull) = R_WH.col(1);
    J.block<3, 1>(0, kHullInclination) = state.yHull() * R_WH.col(2);
    J.block<3, 1>(3, kYawHull) = R_WH.col(2);
    J.block<3, 1>(3, kHullInclination) = R_WH.col(0);

    result.pose_covariance = J * state.covariance * J.transpose();
    result.pose_covariance = 0.5 * (result.pose_covariance + result.pose_covariance.transpose());

    // Twist: only v_x and w_z are states.
    result.twist_covariance(0, 0) = state.covariance(kForwardVelocity, kForwardVelocity);
    result.twist_covariance(5, 5) = state.covariance(kYawRate, kYawRate);
    result.twist_covariance(0, 5) = state.covariance(kForwardVelocity, kYawRate);
    result.twist_covariance(5, 0) = state.covariance(kYawRate, kForwardVelocity);

    // Keep it positive semi-definite (rviz).
    constexpr double kCovarianceFloor = 1.0e-12;
    result.pose_covariance.diagonal().array() += kCovarianceFloor;
    result.twist_covariance.diagonal().array() += kCovarianceFloor;

    return result;
}

inline Eigen::Vector3d stationarySpecificForceBody(double inclination, double yaw_hull, double gravity = 9.81)
{
    const Eigen::Vector3d gravity_hull(0.0, -gravity * std::sin(inclination), -gravity * std::cos(inclination));
    const Eigen::Matrix3d R_HB = hullFromBodyRotation(yaw_hull);
    const Eigen::Vector3d gravity_body = R_HB.transpose() * gravity_hull;
    return -gravity_body;
}

} // namespace crawler_estimator