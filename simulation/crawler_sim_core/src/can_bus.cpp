// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "crawler_sim_core/timing/can_bus.hpp"

#include <algorithm>

namespace crawler_sim
{

CanBus::CanBus(const CanBusParams& p, EventQueue& queue, Rng rng, Receiver rx)
: p_(p), queue_(queue), rng_(std::move(rng)), rx_(std::move(rx))
{
}

double CanBus::frameDuration(int dlc)
{
  // SOF..CRC = 34 + 8*dlc stuffable bits; + CRC delim, ACK, ACK delim, EOF(7), IFS(3) = 13 bits.
  const int stuffable = 34 + 8 * dlc;
  const int max_stuff = (stuffable - 1) / 4;
  int stuff = 0;
  switch (p_.stuffing) {
    case CanBusParams::Stuffing::kNone: stuff = 0; break;
    case CanBusParams::Stuffing::kWorst: stuff = max_stuff; break;
    case CanBusParams::Stuffing::kRandom:
      // Typical payloads produce only a few stuff bits; use a uniform 0..max/2 spread.
      stuff = std::uniform_int_distribution<int>(0, max_stuff / 2)(rng_);
      break;
  }
  return (stuffable + 13 + stuff) / p_.bitrate;
}

void CanBus::enqueue(CanFrame frame, double t)
{
  frame.t_queued = t;
  pending_.push_back(std::move(frame));
  if (!busy_) {
    scheduleArbitration(t);
  }
}

void CanBus::scheduleArbitration(double t)
{
  if (arbitration_scheduled_) {
    return;
  }
  arbitration_scheduled_ = true;
  // Low priority: all frames queued at this same instant take part in arbitration.
  queue_.schedule(t, priority::kBus, [this, t]() { arbitrate(t); });
}

void CanBus::arbitrate(double t)
{
  arbitration_scheduled_ = false;
  if (busy_ || pending_.empty()) {
    return;
  }
  auto it = std::min_element(pending_.begin(), pending_.end(), [](const CanFrame& a, const CanFrame& b) {
    return a.id != b.id ? a.id < b.id : a.t_queued < b.t_queued;
  });
  CanFrame frame = std::move(*it);
  pending_.erase(it);
  busy_ = true;

  double duration = frameDuration(frame.dlc);
  const bool error = p_.error_probability > 0.0 &&
                     std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < p_.error_probability;
  if (error) {
    // Destroyed somewhere in the frame, followed by an error frame (~20 bits); then retried.
    duration = std::uniform_real_distribution<double>(0.1, 1.0)(rng_) * duration + 20.0 / p_.bitrate;
  }
  const double t_end = t + duration;
  busy_time_ += duration;
  queue_.schedule(t_end, priority::kBus - 1, [this, frame, t, t_end, error]() mutable {
    busy_ = false;
    if (error) {
      pending_.push_back(std::move(frame));
    } else {
      if (frame.payload) {
        frame.payload->t_tx = t;  // start of the successful transmission
      }
      rx_(frame, t, t_end);
    }
    if (!pending_.empty()) {
      scheduleArbitration(t_end);
    }
  });
}

void CanBus::startBackground(double t0)
{
  for (std::size_t i = 0; i < p_.background.size(); ++i) {
    if (p_.background[i].period > 0.0) {
      backgroundTick(i, t0, 0);
    }
  }
}

void CanBus::backgroundTick(std::size_t idx, double t0, uint64_t k)
{
  const auto& bg = p_.background[idx];
  const double t = t0 + bg.phase + static_cast<double>(k) * bg.period;
  queue_.schedule(t, priority::kDevice, [this, idx, t0, k, t]() {
    const auto& b = p_.background[idx];
    enqueue(CanFrame{b.id, b.dlc, t, nullptr}, t);
    backgroundTick(idx, t0, k + 1);
  });
}

}  // namespace crawler_sim
