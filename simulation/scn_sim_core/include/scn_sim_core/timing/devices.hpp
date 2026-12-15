// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cmath>

#include "scn_sim_core/dynamics/physics.hpp"
#include "scn_sim_core/engine/config.hpp"
#include "scn_sim_core/timing/can_bus.hpp"
#include "scn_sim_core/timing/gateway.hpp"

namespace crawler_sim
{

/// Shared services the devices need. `bus` is null in ideal communication mode.
struct DeviceContext
{
  EventQueue& queue;
  Physics& physics;
  Gateway& gateway;
  CanBus* bus;
  VibrationSource* vibration{nullptr};
  uint64_t next_measurement_id{0};

  /// Body-frame vibration acceleration at time t (zero without a vibration source).
  Vec3 vibrationAt(const TruthSnapshot& s, double t)
  {
    if (!vibration) {
      return Vec3::Zero();
    }
    const double v_track = 0.5 * (std::abs(s.diag.side[0].track_speed) + std::abs(s.diag.side[1].track_speed));
    return vibration->sample(t, v_track);
  }

  MeasurementPtr newMeasurement(Channel c, double t_s)
  {
    auto m = std::make_shared<Measurement>();
    m->id = next_measurement_id++;
    m->channel = c;
    m->t_s = t_s;
    return m;
  }
};

/// Periodic sensor pipeline shared by IMU and inclinometer:
/// sample (t_s) -> MCU readout (t_r) -> CANopen tick (t_q) -> CAN bus.
void forwardSample(DeviceContext& ctx, const MeasurementPtr& m, const ReadoutParams& readout,
                   const DeviceClock& clock, double can_tick_period, const CanTxParams& can, Rng& rng,
                   double extra_delay = 0.0);

/// IMU board (see ImuConfig): two sensor dies converting at their own rates into data
/// registers, and an MCU loop that reads both registers and sends two CAN frames.
class ImuDevice
{
public:
  ImuDevice(const ImuConfig& cfg, DeviceContext& ctx, Rng rng);
  void start(double t0);

private:
  /// What a die's data register holds: its latest conversion.
  struct Register
  {
    bool valid{false};
    double t_s{0.0};
    Vec3 truth{Vec3::Zero()};
    Vec3 value{Vec3::Zero()};
  };

  void scheduleConversion(int die);
  void convert(int die, double t);
  void scheduleLoop();
  void loop(double t);

  ImuConfig cfg_;
  DeviceContext& ctx_;
  Rng rng_;
  DeviceClock mcu_clock_;
  PeriodicSchedule loop_schedule_;
  std::array<DeviceClock, 2> die_clock_;
  std::array<PeriodicSchedule, 2> die_schedule_;
  std::array<std::array<NoiseChannel, 3>, 2> noise_;
  std::array<Register, 2> reg_;
};

class InclinometerDevice
{
public:
  InclinometerDevice(const InclinometerConfig& cfg, DeviceContext& ctx, Rng rng);
  void start(double t0);

private:
  void scheduleNext();
  void sample(double t);
  void sendAccelFrame(const TruthSnapshot& snap, const Vec3& accel, double t, double t_first);

  InclinometerConfig cfg_;
  DeviceContext& ctx_;
  Rng rng_;
  DeviceClock clock_;
  PeriodicSchedule schedule_;
  InclinometerModel model_;
  uint64_t count_{0};
};

/// CANopen motor driver (see MotorDriverConfig). Every internal sample updates the values
/// mapped into its three TPDOs. Each TPDO is evaluated at its own check rate and sent when its
/// values changed (or its event timer expired), never twice within its inhibit time. With
/// an event timer configured, even unchanged encoder values are transmitted periodically;
/// disabling the timer permits silence at standstill.
class MotorDriverDevice
{
public:
  MotorDriverDevice(int side, const MotorDriverConfig& cfg, DeviceContext& ctx, Rng rng);
  void start(double t0);

private:
  struct Pdo
  {
    int check_every{1};  ///< evaluated every Nth internal sample
    uint64_t first_sample{0};  ///< from MotorPdoConfig::phase
    std::vector<double> value, truth;  ///< latest internal values
    std::vector<double> last_sent;
    bool has_sent{false};
    double last_tx{-1e9};  ///< true time of the last send decision
    bool tx_pending{false};
  };

  void scheduleNext();
  void sample(double t);
  void evaluate(int pdo, double t);
  void transmit(int pdo, double t);

  int side_;
  MotorDriverConfig cfg_;
  DeviceContext& ctx_;
  Rng rng_;
  DeviceClock clock_;
  PeriodicSchedule schedule_;
  EncoderModel encoder_;
  NoiseChannel current_noise_, voltage_noise_[2];
  double current_filtered_{0.0};
  bool has_sample_{false};
  double latest_t_{0.0};
  uint64_t count_{0};
  std::array<Pdo, 3> pdo_;
};

}  // namespace crawler_sim
