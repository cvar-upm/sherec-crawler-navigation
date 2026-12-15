// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

#include "details/geometric_integrator.hpp"

using crawler_odometry::details::GeometricIntegrator;
using crawler_odometry::details::encoder_delta;
using crawler_odometry::details::sensor_to_body;

TEST(GeometricIntegrator, RequiresHeading) {
  GeometricIntegrator i;
  i.reset();
  EXPECT_FALSE(i.integrate(1, 1));
  EXPECT_FALSE(i.update_specific_force({0, 0, 1}, 0.2));
  EXPECT_FALSE(i.has_heading());
}

TEST(GeometricIntegrator, StraightAndTurning) {
  GeometricIntegrator i;
  i.reset();
  ASSERT_TRUE(i.update_specific_force({1, 0, 0}, 0.2));
  ASSERT_TRUE(i.integrate(1, 1));
  EXPECT_NEAR(i.pose().x, 1, 1e-12);
  ASSERT_TRUE(i.update_specific_force({0, -1, 0}, 0.2));
  EXPECT_NEAR(i.pose().yaw, std::numbers::pi / 2, 1e-12);
  ASSERT_TRUE(i.integrate(1, 1));
  EXPECT_NEAR(i.pose().x, 1 + std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(i.pose().y, std::sqrt(0.5), 1e-12);
}

TEST(GeometricIntegrator, EncoderWrap) {
  EXPECT_EQ(encoder_delta(std::numeric_limits<std::int32_t>::min(),
                          std::numeric_limits<std::int32_t>::max()), 1);
  EXPECT_EQ(encoder_delta(std::numeric_limits<std::int32_t>::max(),
                          std::numeric_limits<std::int32_t>::min()), -1);
}

TEST(GeometricIntegrator, MountingTransform) {
  const auto v = sensor_to_body({1, 0, 0}, {0, 0, std::numbers::pi / 2});
  EXPECT_NEAR(v[0], 0, 1e-12);
  EXPECT_NEAR(v[1], 1, 1e-12);
}
