// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <functional>
#include <string>
#include <vector>

#include "crawler_sim_core/io/messages.hpp"
#include "crawler_sim_core/timing/event_queue.hpp"

namespace crawler_sim
{

struct CanFrame
{
  uint32_t id{0};        ///< 11-bit identifier; lower wins arbitration
  int dlc{8};            ///< data bytes
  double t_queued{0.0};
  MeasurementPtr payload;  ///< null for background traffic
};

struct CanBusParams
{
  enum class Stuffing { kNone, kWorst, kRandom };

  double bitrate{500000.0};
  Stuffing stuffing{Stuffing::kRandom};
  double error_probability{0.0};  ///< probability that a transmission is destroyed and retried

  struct Background
  {
    std::string name;
    uint32_t id{0};
    int dlc{0};
    double period{0.01};
    double phase{0.0};
  };
  std::vector<Background> background;  ///< other periodic traffic (SYNC, heartbeats, ...)
};

/// Single classic CAN 2.0A bus. Frames are queued with a time, compete in bitwise
/// arbitration whenever the bus becomes idle (lowest ID wins), and are delivered to the
/// receiver at the end of the frame.
class CanBus
{
public:
  using Receiver = std::function<void(const CanFrame&, double t_start, double t_end)>;

  CanBus(const CanBusParams& p, EventQueue& queue, Rng rng, Receiver rx);

  /// Must be called at true time `t` (from inside an event).
  void enqueue(CanFrame frame, double t);

  /// Start periodic background traffic.
  void startBackground(double t0);

  /// Frame duration on the wire, including interframe space.
  double frameDuration(int dlc);

  double busLoad(double t) const { return t > 0.0 ? busy_time_ / t : 0.0; }

private:
  void scheduleArbitration(double t);
  void arbitrate(double t);
  void backgroundTick(std::size_t idx, double t0, uint64_t k);

  CanBusParams p_;
  EventQueue& queue_;
  Rng rng_;
  Receiver rx_;
  std::vector<CanFrame> pending_;
  bool busy_{false};
  bool arbitration_scheduled_{false};
  double busy_time_{0.0};
};

}  // namespace crawler_sim
