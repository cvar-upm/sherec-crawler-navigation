// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <cstdint>
#include <functional>
#include <queue>
#include <vector>

namespace crawler_sim
{

/// Event priorities for events scheduled at the same instant (lower runs first).
namespace priority
{
constexpr int kScenario = 0;     ///< parameter changes take effect before anything samples
constexpr int kControl = 10;     ///< drive controller updates the motor references
constexpr int kSample = 20;      ///< sensors sample the physical truth
constexpr int kDevice = 30;      ///< readout, CAN queuing inside devices
constexpr int kBus = 40;         ///< CAN arbitration (after every frame queued at this instant)
constexpr int kGateway = 50;     ///< gateway timestamping and output
constexpr int kLog = 60;         ///< ground-truth logging
}  // namespace priority

/// Deterministic discrete-event queue ordered by (time, priority, insertion order).
class EventQueue
{
public:
  using Callback = std::function<void()>;

  void schedule(double t, int prio, Callback fn)
  {
    heap_.push(Event{t, prio, next_seq_++, std::move(fn)});
  }

  bool empty() const { return heap_.empty(); }
  double nextTime() const { return heap_.top().t; }

  /// Removes and returns the earliest event's callback.
  Callback pop(double* t)
  {
    Event e = heap_.top();
    heap_.pop();
    if (t) {
      *t = e.t;
    }
    return std::move(e.fn);
  }

private:
  struct Event
  {
    double t;
    int prio;
    uint64_t seq;
    Callback fn;
  };
  struct Later
  {
    bool operator()(const Event& a, const Event& b) const
    {
      if (a.t != b.t) return a.t > b.t;
      if (a.prio != b.prio) return a.prio > b.prio;
      return a.seq > b.seq;
    }
  };
  std::priority_queue<Event, std::vector<Event>, Later> heap_;
  uint64_t next_seq_{0};
};

}  // namespace crawler_sim
