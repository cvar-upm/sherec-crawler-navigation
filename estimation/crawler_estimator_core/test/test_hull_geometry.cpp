// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include "crawler_estimator_core/hull_geometry.hpp"

namespace ce = crawler_estimator;

namespace
{

constexpr double kPi =
  3.14159265358979323846;

}  // namespace

TEST(HullGeometry, FloorProducesHorizontalPose)
{
  ce::PlanarHullState state;
  state.mean[ce::kXHull] = 1.0;
  state.mean[ce::kYHull] = 2.0;
  state.mean[ce::kYawHull] = 0.0;
  state.mean[ce::kHullInclination] = 0.0;

  ce::HullReference hull;
  const ce::SpatialState spatial =
    ce::toSpatialState(state, hull);

  EXPECT_NEAR(spatial.position_world.x(), 1.0, 1e-12);
  EXPECT_NEAR(spatial.position_world.y(), 2.0, 1e-12);
  EXPECT_NEAR(spatial.position_world.z(), 0.0, 1e-12);
}

TEST(HullGeometry, VerticalWallMapsHullYToWorldZ)
{
  ce::PlanarHullState state;
  state.mean[ce::kYHull] = 2.0;
  state.mean[ce::kHullInclination] = 0.5 * kPi;

  ce::HullReference hull;
  const ce::SpatialState spatial =
    ce::toSpatialState(state, hull);

  EXPECT_NEAR(spatial.position_world.x(), 0.0, 1e-12);
  EXPECT_NEAR(spatial.position_world.y(), 0.0, 1e-12);
  EXPECT_NEAR(spatial.position_world.z(), 2.0, 1e-12);
}

TEST(HullGeometry, MatchesSimulatorWallGravityConvention)
{
  const Eigen::Vector3d f =
    ce::stationarySpecificForceBody(
      0.5 * kPi,
      0.5 * kPi);

  EXPECT_NEAR(f.x(), 9.81, 1e-12);
  EXPECT_NEAR(f.y(), 0.0, 1e-12);
  EXPECT_NEAR(f.z(), 0.0, 1e-12);
}
TEST(HullGeometry, PoseCovarianceMatchesNumericalJacobian)
{
  ce::PlanarHullState state;
  state.mean[ce::kXHull] = 0.7;
  state.mean[ce::kYHull] = -1.3;
  state.mean[ce::kYawHull] = 2.1;
  state.mean[ce::kHullInclination] = 1.2;

  ce::HullReference hull;
  hull.origin_world = Eigen::Vector3d(0.5, -0.2, 1.0);
  hull.heading = 0.4;

  // Random symmetric positive definite P.
  Eigen::Matrix<double, ce::kStateSize, ce::kStateSize> A;
  A.setRandom();
  state.covariance = A * A.transpose() + 0.1 * ce::StateCovariance::Identity();

  const ce::SpatialState nominal = ce::toSpatialState(state, hull);
  const Eigen::Matrix3d R0 = nominal.orientation_world_body.toRotationMatrix();

  Eigen::Matrix<double, 6, ce::kStateSize> J_numeric;
  const double h = 1.0e-6;
  for (int i = 0; i < static_cast<int>(ce::kStateSize); ++i) {
    ce::PlanarHullState perturbed = state;
    perturbed.mean[i] += h;
    const ce::SpatialState s = ce::toSpatialState(perturbed, hull);
    // World-frame rotation: R = Exp(dphi) * R0.
    const Eigen::AngleAxisd delta(s.orientation_world_body.toRotationMatrix() * R0.transpose());
    J_numeric.block<3, 1>(0, i) = (s.position_world - nominal.position_world) / h;
    J_numeric.block<3, 1>(3, i) = delta.angle() * delta.axis() / h;
  }

  const Eigen::Matrix<double, 6, 6> expected = J_numeric * state.covariance * J_numeric.transpose();
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      EXPECT_NEAR(nominal.pose_covariance(r, c), expected(r, c), 1e-4) << r << "," << c;
    }
  }

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigen(nominal.pose_covariance);
  EXPECT_GE(eigen.eigenvalues().minCoeff(), 0.0);
}

TEST(HullGeometry, TwistCovarianceUsesVelocityAndYawRate)
{
  ce::PlanarHullState state;
  state.covariance.setZero();
  state.covariance(ce::kForwardVelocity, ce::kForwardVelocity) = 0.04;
  state.covariance(ce::kYawRate, ce::kYawRate) = 0.01;
  state.covariance(ce::kForwardVelocity, ce::kYawRate) = 0.005;
  state.covariance(ce::kYawRate, ce::kForwardVelocity) = 0.005;

  const ce::SpatialState spatial = ce::toSpatialState(state, ce::HullReference{});

  EXPECT_NEAR(spatial.twist_covariance(0, 0), 0.04, 1e-9);
  EXPECT_NEAR(spatial.twist_covariance(5, 5), 0.01, 1e-9);
  EXPECT_NEAR(spatial.twist_covariance(0, 5), 0.005, 1e-12);
  EXPECT_NEAR(spatial.twist_covariance(1, 1), 0.0, 1e-9);
}
