// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Checks of the configuration loader: typos and invalid values must be reported, not ignored.

#include <string>

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "crawler_sim_core/engine/config.hpp"

using namespace crawler_sim;

namespace
{

SimConfig defaults()
{
  return loadConfig({CRAWLER_SIM_CONFIG_DIR "/default.yaml"});
}

/// Message of the exception thrown by applying `yaml` on top of the defaults ("" = none).
std::string applyError(const std::string& yaml)
{
  SimConfig c = defaults();
  try {
    applyConfig(YAML::Load(yaml), c);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

bool hasError(const std::vector<std::string>& errors, const std::string& key)
{
  for (const auto& e : errors) {
    if (e.rfind(key + ":", 0) == 0) return true;
  }
  return false;
}

}  // namespace

TEST(Config, ShippedFilesAreValid)
{
  EXPECT_TRUE(configErrors(defaults()).empty());
  for (const char* s : {"wall_slide", "wet_patch", "floor_ideal"}) {
    EXPECT_NO_THROW(loadConfig({CRAWLER_SIM_CONFIG_DIR "/default.yaml",
                                std::string(CRAWLER_SIM_CONFIG_DIR "/scenarios/") + s + ".yaml"}))
        << s;
  }
}

TEST(Config, UnknownKeysAreReported)
{
  const std::string e = applyError(
      "sensors:\n"
      "  imu:\n"
      "    loop_rat: 100\n"
      "    clock: {drift: 5}\n"
      "events:\n"
      "  - {t: 1.0, mu_scal: 0.5}\n");
  EXPECT_NE(e.find("sensors.imu.loop_rat"), std::string::npos) << e;
  EXPECT_NE(e.find("sensors.imu.clock.drift"), std::string::npos) << e;
  EXPECT_NE(e.find("events[0].mu_scal"), std::string::npos) << e;
  EXPECT_EQ(applyError("sensors:\n  imu:\n    loop_rate: 100\nevents: []\n"), "");
}

TEST(Config, UnknownOptionStringsAreReported)
{
  EXPECT_NE(applyError("communication:\n  gateway:\n    stamp_mode: batchh\n").find("batchh"), std::string::npos);
  EXPECT_NE(applyError("communication:\n  gateway:\n    race: {mode: always}\n").find("always"), std::string::npos);
  EXPECT_NE(applyError("sensors:\n  imu:\n    read_order: gyro\n").find("read_order"), std::string::npos);
}

TEST(Config, InvalidValuesAreReported)
{
  SimConfig c = defaults();
  c.imu.gyro.rate = 0.0;
  c.imu.frame_spacing_probs = {0.5, 0.2};
  c.inclinometer.can.id = c.imu.accel.can.id;
  c.inclinometer.accel.delay_max = c.inclinometer.accel.delay_min - 1e-3;
  c.motors[kLeft].pdo[kPdoCurrent].on_change = false;
  c.motors[kLeft].pdo[kPdoCurrent].event_timer = 0.0;
  c.comm.gateway.race[GatewayParams::kRaceMotor].stream_delay_min = -1.0;
  const auto errors = configErrors(c);
  EXPECT_TRUE(hasError(errors, "sensors.imu.gyro.rate"));
  EXPECT_TRUE(hasError(errors, "sensors.imu.frame_spacing_ticks"));
  EXPECT_TRUE(hasError(errors, "sensors.inclinometer.can.id"));
  EXPECT_TRUE(hasError(errors, "sensors.inclinometer.accel_frame.delay_max"));
  EXPECT_TRUE(hasError(errors, "sensors.motors.left.pdo.current"));
  EXPECT_TRUE(hasError(errors, "communication.gateway.race.motor.stream_delay_min"));
  EXPECT_EQ(errors.size(), 6u);
  EXPECT_THROW(validateConfig(c), std::runtime_error);
}
