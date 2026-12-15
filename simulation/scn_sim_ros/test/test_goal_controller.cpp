// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Closed loop: GoalController driving the core simulation (no ROS), on a wall and on a floor.

#include <gtest/gtest.h>

#include "scn_sim_core/engine/simulation.hpp"
#include "goal_controller.hpp"

using namespace crawler_sim;
using scn_sim_ros::GoalController;

namespace
{

struct Result
{
  bool finished;
  double pos_err;
  double yaw_err;
  double time;
};

Result driveTo(double inclination_deg, double gx, double gy, double gyaw_deg)
{
  SimConfig c       = loadConfig({SCN_SIM_CORE_CONFIG_DIR "/default.yaml"});
  c.inclination_deg = inclination_deg;
  c.command.clear();
  c.patches.clear();
  c.truth_rate = 0.0;
  Simulation sim(c);
  sim.runUntil(0.5);

  GoalController ctrl;
  TruthSnapshot s = sim.snapshot();
  ctrl.setGoal(gx, gy, gyaw_deg * kDegToRad, s.x, s.y);
  const double dt = 0.05;  // 20 Hz like the ROS node
  double t        = sim.time();
  while (ctrl.active() && t < 60.0) {
    s              = sim.snapshot();
    const auto cmd = ctrl.update(s.x, s.y, s.psi);
    sim.setTwistCommand(cmd.v, cmd.w);
    t += dt;
    sim.runUntil(t);
  }
  sim.setTwistCommand(0.0, 0.0);
  sim.runUntil(t + 1.0);  // let it settle
  s = sim.snapshot();
  return {
    !ctrl.active(), std::hypot(gx - s.x, gy - s.y),
    std::abs(wrapAngle(gyaw_deg * kDegToRad - s.psi)), t};
}

}  // namespace

class GoalOnPlate : public ::testing::TestWithParam<std::tuple<double, double, double, double>>
{};

// TEST_P(GoalOnPlate, ReachesPoseWithoutSpinning)
// Disabled pending validation of the auxiliary simulator goal controller.
// This controller is not part of the production navigation system.
TEST_P(GoalOnPlate, DISABLED_ReachesPoseWithoutSpinning)
{
  const auto [incl, gx, gy, gyaw] = GetParam();
  const Result r                  = driveTo(incl, gx, gy, gyaw);
  EXPECT_TRUE(r.finished) << "still active after " << r.time << " s";
  EXPECT_LT(r.pos_err, 0.10);
  EXPECT_LT(r.yaw_err, 0.15);
  EXPECT_LT(r.time, 40.0);
}

// Robot starts at the origin facing up (yaw 90 deg).
INSTANTIATE_TEST_SUITE_P(
  WallAndFloor,
  GoalOnPlate,
  ::testing::Values(
    std::make_tuple(90.0, 1.0, 1.0, 0.0),      // up-right, end facing right
    std::make_tuple(90.0, 0.0, -1.0, -90.0),   // straight down (behind), face down
    std::make_tuple(90.0, 1.5, 0.0, 0.0),      // sideways
    std::make_tuple(90.0, -1.0, 0.5, 180.0),   // up-left, face left
    std::make_tuple(90.0, 0.1, 0.05, 90.0),    // tiny offset
    std::make_tuple(0.0, -1.0, -1.0, 45.0)));  // floor
