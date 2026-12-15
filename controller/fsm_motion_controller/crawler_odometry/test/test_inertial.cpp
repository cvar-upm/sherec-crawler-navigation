// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "details/inertial_integrator.hpp"

using crawler_odometry::details::InertialIntegrator;

TEST(InertialIntegrator, GyroPropagatesYawWithoutGravity) {
  InertialIntegrator i;
  i.reset(0.0);
  EXPECT_TRUE(i.integrate_gyro(0.2, 0.5));
  EXPECT_NEAR(i.pose().yaw, 0.1, 1e-12);
  EXPECT_TRUE(i.integrate_tracks(1.0, 1.0));
  EXPECT_NEAR(i.pose().x, std::cos(0.05), 1e-12);
  EXPECT_NEAR(i.pose().y, std::sin(0.05), 1e-12);
}

TEST(InertialIntegrator, GravityCorrectsDriftAndAnchorsAtCurrentYaw) {
  InertialIntegrator i;
  i.reset(0.0);
  i.integrate_gyro(0.2, 1.0);
  EXPECT_TRUE(i.correct_gravity({1.0, 0.0, 0.0}, 0.2, 1.0));
  EXPECT_NEAR(i.pose().yaw, 0.2, 1e-12);
  i.integrate_gyro(0.3, 1.0);
  EXPECT_TRUE(i.correct_gravity({1.0, 0.0, 0.0}, 0.2, 0.5));
  EXPECT_NEAR(i.pose().yaw, 0.35, 1e-12);
}

TEST(InertialIntegrator, HorizontalGravityCannotCorrectYaw) {
  InertialIntegrator i;
  i.reset(0.0);
  i.integrate_gyro(1.0, 0.1);
  EXPECT_FALSE(i.correct_gravity({0.0, 0.0, 1.0}, 0.2, 1.0));
  EXPECT_NEAR(i.pose().yaw, 0.1, 1e-12);
}

TEST(InertialIntegrator, InvalidTimestepIgnored) {
  InertialIntegrator i;
  i.reset(0.0);
  EXPECT_FALSE(i.integrate_gyro(1.0, -0.1));
  EXPECT_FALSE(i.integrate_gyro(1.0, 0.0));
  EXPECT_NEAR(i.pose().yaw, 0.0, 1e-12);
}
