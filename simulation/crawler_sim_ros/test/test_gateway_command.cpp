// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// The simulator's cmd_vel conversion must be CrawlerSenderBlock's (crawler_tcp_interface).
#include <gtest/gtest.h>

#include "crawler_sim_ros/gateway_command.hpp"

using crawler_sim_ros::GatewayCommand;

TEST(GatewayCommand, StraightMotor2Mirrored)
{
  const GatewayCommand g;  // track width 0.796 m, 0.00625 m per rev, max 2999 rpm, motor 1 right
  const auto rpm = g.twistToRpm(0.1, 0.0);
  EXPECT_EQ(rpm[0], 960);   // 0.1 * 60 / 0.00625
  EXPECT_EQ(rpm[1], -960);  // motor 2 mirrored
  const auto tracks = g.rpmToTracks(rpm);
  EXPECT_NEAR(tracks[0], 0.1, 1e-12);  // left
  EXPECT_NEAR(tracks[1], 0.1, 1e-12);  // right
}

TEST(GatewayCommand, TurnUsesSenderTrackWidth)
{
  const GatewayCommand g;
  const auto rpm = g.twistToRpm(0.0, 0.5);  // v1 = +0.199 (right), v2 = -0.199 (left): 1910.4 rpm
  EXPECT_EQ(rpm[0], 1910);
  EXPECT_EQ(rpm[1], 1910);
  const auto tracks = g.rpmToTracks(rpm);
  EXPECT_NEAR(tracks[0], -1910 * 0.00625 / 60.0, 1e-12);
  EXPECT_NEAR(tracks[1], 1910 * 0.00625 / 60.0, 1e-12);
}

TEST(GatewayCommand, ClampAndTruncate)
{
  const GatewayCommand g;
  const auto fast = g.twistToRpm(1.0, 0.0);  // 9600 rpm
  EXPECT_EQ(fast[0], 2999);
  EXPECT_EQ(fast[1], -2999);
  const auto slow = g.twistToRpm(0.0001, 0.0);  // 0.96 rpm -> 0, as static_cast truncates
  EXPECT_EQ(slow[0], 0);
  EXPECT_EQ(slow[1], 0);
}

TEST(GatewayCommand, Motor1Left)
{
  GatewayCommand::Params p;
  p.motor1_right = false;
  const GatewayCommand g(p);
  const auto tracks = g.rpmToTracks({960, 0});
  EXPECT_NEAR(tracks[0], 0.1, 1e-12);  // motor 1 drives the left track
  EXPECT_NEAR(tracks[1], 0.0, 1e-12);
}
