// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdio>
#include <string>

#include "crawler_sim_core/io/messages.hpp"

namespace crawler_sim
{

/// Writes the three layers into separate CSV files in `dir`:
///   truth_state.csv          physical truth + slip labels   (simulator only)
///   truth_timing.csv         t_s/t_r/t_q/t_tx/t_g/T_k per message channel (simulator only)
///   obs_imu.csv, obs_inclinometer*.csv, obs_motor_status.csv   what an estimator may read
class CsvSink : public SimulationSink
{
public:
  explicit CsvSink(const std::string& dir);
  ~CsvSink() override;
  CsvSink(const CsvSink&) = delete;
  CsvSink& operator=(const CsvSink&) = delete;

  void onState(const StateTruth& s) override;
  void onImu(const ObsVector3& o) override;
  void onInclination(const ObsInclination& o) override;
  void onInclinometerAccel(const ObsInclinometerAccel& o) override;
  void onMotorStatus(const ObsMotorStatus& o) override;
  void onTiming(const TimingTruth& t) override;

private:
  std::FILE* state_{nullptr};
  std::FILE* timing_{nullptr};
  std::FILE* imu_{nullptr};
  std::FILE* incl_{nullptr};
  std::FILE* incl_acc_{nullptr};
  std::FILE* motor_{nullptr};
};

}  // namespace crawler_sim
