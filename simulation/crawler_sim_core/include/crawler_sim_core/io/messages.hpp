// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <memory>
#include <vector>

#include "crawler_sim_core/dynamics/physics.hpp"

namespace crawler_sim
{

/// One channel = one kind of CAN frame. Each motor driver sends three TPDOs.
enum class Channel : int {
  kGyro = 0,
  kAccel,
  kInclinometer,       ///< tilt angles
  kInclinometerAccel,  ///< second inclinometer frame: acceleration and temperature
  kMotorEncoderL,  ///< ticks, rpm, temperature
  kMotorEncoderR,
  kMotorCurrentL,  ///< actual and filtered current
  kMotorCurrentR,
  kMotorVoltageL,  ///< power and logic supply voltage
  kMotorVoltageR,
};
constexpr int kNumChannels = 10;

/// Motor TPDO groups, in Channel order.
enum MotorPdo : int { kPdoEncoder = 0, kPdoCurrent = 1, kPdoVoltage = 2 };

inline bool isMotor(Channel c) { return static_cast<int>(c) >= static_cast<int>(Channel::kMotorEncoderL); }
inline Channel motorChannel(int pdo, int side)
{
  return static_cast<Channel>(static_cast<int>(Channel::kMotorEncoderL) + 2 * pdo + side);
}

inline const char* channelName(Channel c)
{
  switch (c) {
    case Channel::kGyro: return "gyro";
    case Channel::kAccel: return "accel";
    case Channel::kInclinometer: return "inclinometer";
    case Channel::kInclinometerAccel: return "inclinometer_accel";
    case Channel::kMotorEncoderL: return "motor_encoder_l";
    case Channel::kMotorEncoderR: return "motor_encoder_r";
    case Channel::kMotorCurrentL: return "motor_current_l";
    case Channel::kMotorCurrentR: return "motor_current_r";
    case Channel::kMotorVoltageL: return "motor_voltage_l";
    case Channel::kMotorVoltageR: return "motor_voltage_r";
  }
  return "unknown";
}

// ---------------------------------------------------------------------------------------
// Layer 1: physical truth.
// ---------------------------------------------------------------------------------------

struct SlipLabels
{
  std::array<bool, 2> track_slip{{false, false}};  ///< longitudinal slip per track
  bool lateral_slip{false};
  bool sliding{false};  ///< body moves although tracks are (nearly) still, e.g. gravity sliding
  bool detached{false};
};

struct StateTruth
{
  TruthSnapshot snap;
  SlipLabels labels;
};

// ---------------------------------------------------------------------------------------
// Layer 2: one physical measurement and its complete timing truth (simulator-internal).
// ---------------------------------------------------------------------------------------

/// One sensor reading and its timing chain:
///   t_s  physical sampling instant
///   t_r  read out by the device controller
///   t_q  frame queued for CAN transmission
///   t_tx frame won arbitration and started transmitting
///   t_g  frame fully received by the gateway
/// Unset times are NaN. `truth` holds the noise-free values at t_s; `value` holds what
/// the sensor reported:
///   gyro / accel     [x, y, z]
///   inclinometer     [roll, pitch]
///   inclinometer acc [x, y, z, temperature]
///   motor encoder    [counts, rpm, temperature]
///   motor current    [current, filtered current]
///   motor voltage    [power, logic]
struct Measurement
{
  uint64_t id{0};
  Channel channel{Channel::kGyro};
  double t_s{kNaN}, t_r{kNaN}, t_q{kNaN}, t_tx{kNaN}, t_g{kNaN};
  std::vector<double> truth;
  std::vector<double> value;
};
using MeasurementPtr = std::shared_ptr<Measurement>;

// ---------------------------------------------------------------------------------------
// Layer 3: what the real system exposes (gateway output). This is all an estimator may use.
// ---------------------------------------------------------------------------------------

struct ObsVector3
{
  uint64_t seq{0};    ///< gateway output counter
  double stamp{0.0};  ///< gateway timestamp T_k (gateway clock, quantised) [s]
  int64_t stamp_raw{0};  ///< the same timestamp as the gateway sends it (integer, timestamp_unit)
  /// Time the gateway emitted the message, i.e. when the host receives it (no transport latency
  /// modelled; host clock = simulation clock). Observable on a real host, unlike t_s. [s]
  double arrival{0.0};
  Channel channel{Channel::kGyro};
  Vec3 value{Vec3::Zero()};
};

struct ObsInclination
{
  uint64_t seq{0};
  double stamp{0.0};
  int64_t stamp_raw{0};
  double arrival{0.0};  ///< see ObsVector3::arrival
  Vec3 angles{Vec3::Zero()};  ///< angle_x, angle_y, angle_z [rad]: asin(f_i / |f|) (SCL3300)
};

/// Second inclinometer message: the sensor's acceleration and temperature.
struct ObsInclinometerAccel
{
  uint64_t seq{0};
  double stamp{0.0};
  int64_t stamp_raw{0};
  double arrival{0.0};  ///< see ObsVector3::arrival
  Vec3 accel{Vec3::Zero()};  ///< specific force [m/s^2], sensor frame
  double temperature{0.0};   ///< [degC]
};

/// One motor inside the combined status. Each field group comes from one TPDO.
///   valid: this TPDO has arrived at least once
///   fresh: this TPDO triggered the message (always false if the gateway does not report it,
///          see gateway.report_fresh_flags)
struct ObsMotorChannel
{
  bool encoder_valid{false}, encoder_fresh{false};
  int64_t position_counts{0};
  double velocity_rpm{0.0};
  double temperature{0.0};

  bool current_valid{false}, current_fresh{false};
  double current{0.0};           ///< [A]
  double current_filtered{0.0};  ///< [A]

  bool voltage_valid{false}, voltage_fresh{false};
  double voltage_power{0.0};     ///< [V]
  double voltage_logic{0.0};     ///< [V]
};

/// Combined left/right status. The gateway emits one whenever any of the six motor TPDOs
/// arrives; every other field group repeats the latest (stale) value it holds.
struct ObsMotorStatus
{
  uint64_t seq{0};
  double stamp{0.0};
  int64_t stamp_raw{0};
  double arrival{0.0};  ///< see ObsVector3::arrival
  std::array<ObsMotorChannel, 2> motor;
};

/// Timing truth for one channel of one gateway output. Joins with the observable
/// stream on `gateway_seq`. A motor status output produces one entry per field group.
struct TimingTruth
{
  uint64_t gateway_seq{0};
  Channel channel{Channel::kGyro};
  bool fresh{true};      ///< this channel's frame triggered the output
  /// Gateway race: the triggering frame was stamped, but the object dictionary still held
  /// the previous frame of the same CAN ID, so `measurement` is that older one.
  bool payload_stale{false};
  uint64_t trigger_id{0};  ///< measurement id of the frame that triggered the output
  double t_stamp{kNaN};  ///< true time the timestamp was taken (CAN RX interrupt)
  double t_out{kNaN};    ///< true time the gateway emitted the message
  double stamp{kNaN};    ///< T_k
  MeasurementPtr measurement;  ///< what was actually delivered
};

/// Receives everything the simulation produces. Implementations decide where it goes
/// (CSV files, ROS topics, test assertions).
class SimulationSink
{
public:
  virtual ~SimulationSink() = default;
  virtual void onState(const StateTruth&) {}
  virtual void onImu(const ObsVector3&) {}
  virtual void onInclination(const ObsInclination&) {}
  virtual void onInclinometerAccel(const ObsInclinometerAccel&) {}
  virtual void onMotorStatus(const ObsMotorStatus&) {}
  virtual void onTiming(const TimingTruth&) {}
};

}  // namespace crawler_sim
