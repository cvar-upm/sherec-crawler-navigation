// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <map>
#include <utility>
#include <vector>

#include "crawler_sim_core/timing/can_bus.hpp"
#include "crawler_sim_core/timing/device_clock.hpp"

namespace crawler_sim
{

struct GatewayParams
{
  enum class StampMode { kArrival, kBatch };
  /// When the streaming task reads a frame's content from the CANopen object dictionary:
  ///  kNone:    always after the dictionary was updated with that frame
  ///  kRandom:  before the update with probability `probability`
  ///  kOdCycle: the dictionary is updated on the next tick of `od_update_period`; the streaming
  ///            task runs `stream_delay` after the timestamp; whichever comes first wins
  /// Reading before the update delivers the previous frame of the same CAN ID with the new
  /// frame's timestamp.
  enum class RaceMode { kNone, kRandom, kOdCycle };
  struct Race
  {
    RaceMode mode{RaceMode::kOdCycle};
    double probability{0.5};       ///< kRandom
    double od_update_period{1e-3}; ///< kOdCycle: CANopen cycle of the gateway [s]
    double stream_delay_min{0.0};  ///< kOdCycle: timestamp -> streaming task [s]
    double stream_delay_max{5e-4};
  };
  /// Race settings per source (the frames of each source reach the gateway at different phases).
  enum RaceSource : int { kRaceImu = 0, kRaceInclinometer = 1, kRaceMotor = 2 };

  double processing_latency{5e-6};   ///< frame end -> timestamp (CAN RX interrupt) [s]
  double processing_jitter{5e-6};    ///< extra uniform delay in [0, jitter] [s]
  double timestamp_resolution{1e-3}; ///< stamps are truncated to this resolution [s]; 0 = exact
  double timestamp_unit{1e-4};       ///< unit of the integer timestamp in the message [s]
  ClockParams clock;
  StampMode stamp_mode{StampMode::kArrival};
  double batch_period{1e-3};         ///< kBatch: frames are stamped together at each flush [s]
  bool report_fresh_flags{true};     ///< motor status tells which TPDO triggered it

  std::array<Race, 3> race;  ///< indexed by RaceSource

  /// Same race settings for every source.
  void setRace(const Race& r) { race.fill(r); }
};

/// CAN-to-host gateway. It timestamps each received frame in the CAN RX interrupt with its
/// own (quantised, drifting) clock. A received frame updates the CANopen object dictionary
/// (one entry per CAN ID), and a streaming task builds the observable message from the
/// dictionary. Every motor TPDO triggers one combined left/right motor status that carries
/// the latest dictionary value of all six TPDOs.
class Gateway
{
public:
  Gateway(const GatewayParams& p, EventQueue& queue, Rng rng, SimulationSink*& sink);

  /// CAN receiver callback.
  void onFrame(const CanFrame& frame, double t_start, double t_end);

  /// Ideal (synchronous) mode: emit with the exact sampling time, in sampling-time order.
  void emitIdeal(const MeasurementPtr& m);

  /// Ideal mode: devices hand a sample over a little after taking it (the IMU at its next loop,
  /// a motor TPDO at its send decision), so outputs are held this long and released sorted by
  /// sampling time. Must exceed the longest such hand-over delay.
  static constexpr double kIdealReorderWindow = 0.02;  // [s]

  uint64_t outputs() const { return seq_; }

private:
  struct Pending
  {
    MeasurementPtr trigger;
    double t_stamp;
    double stamp;
  };
  /// Gateway clock reading at true time t, truncated to the resolution.
  double stampAt(double t) const;
  /// Ideal gateway: the next tick of the resolution at or after the sampling time t_s.
  double idealStampAt(double t_s) const;
  /// Streaming task: builds the output for `p.trigger` from the object dictionary.
  void stream(const Pending& p, double t_out);
  void flushBatch(double t);
  void releaseIdeal(double t);

  GatewayParams p_;
  EventQueue& queue_;
  Rng rng_;
  SimulationSink*& sink_;
  DeviceClock clock_;
  uint64_t seq_{0};
  std::array<MeasurementPtr, kNumChannels> od_;  ///< object dictionary, one entry per CAN frame type
  std::vector<Pending> batch_;
  bool batch_scheduled_{false};
  std::multimap<std::pair<double, uint64_t>, MeasurementPtr> ideal_;  ///< by (t_s, id)
};

}  // namespace crawler_sim
