// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>

#include "crawler_sim_core/engine/config.hpp"
#include "crawler_sim_core/timing/devices.hpp"

namespace crawler_sim
{

/// Event-driven crawler simulation. Every event (sensor sample, CAN frame, gateway
/// output, controller tick...) runs at its exact time. Before each event the continuous
/// dynamics are integrated up to that instant, so sensors always see the true state at
/// their true sampling time.
///
/// Layers produced through the SimulationSink:
///  1. physical truth (onState),
///  2. measurement timing truth (onTiming),
///  3. observable gateway messages (onImu / onInclination / onInclinometerAccel / onMotorStatus).
class Simulation
{
public:
  explicit Simulation(const SimConfig& cfg);
  ~Simulation();
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;

  void setSink(SimulationSink* sink) { sink_ = sink; }

  /// Process all events up to and including time t, then integrate to t.
  void runUntil(double t);
  double time() const { return physics_->time(); }

  // ---- interactive control (ROS wrapper, tests) --------------------------------------
  /// Body twist command; it expires after drive.command_timeout.
  void setTwistCommand(double v, double w);
  /// Direct track speed command [m/s]; it expires after drive.command_timeout.
  void setTrackCommand(double v_left, double v_right);
  void setSurface(double inclination_rad, double heading_rad);
  void setMuScale(double s);
  void setAdhesionScale(double s);
  /// Place the robot at rest at a hull pose (motors and bristles are reset too). The command
  /// profile restarts from its first segment.
  void teleport(double x, double y, double psi);
  /// While held, the command profile commands standstill (sensors keep running). Releasing it
  /// starts the profile from its first segment at the current time.
  void holdProfile(bool hold);
  bool profileHeld() const { return profile_held_; }

  // ---- inspection --------------------------------------------------------------------
  TruthSnapshot snapshot() const { return physics_->snapshot(); }
  SlipLabels labels(const TruthSnapshot& s) const;
  const char* commandSourceName() const
  {
    switch (source_) {
      case CommandSource::kTwist: return "twist";
      case CommandSource::kTracks: return "tracks";
      default: return "profile";
    }
  }
  const SimConfig& config() const { return cfg_; }
  const InclinedPlane& plane() const { return *plane_; }
  const ContactMap& contacts() const { return physics_->contacts(); }
  const CanBus* bus() const { return bus_.get(); }
  const Gateway& gateway() const { return *gateway_; }

private:
  void controlTick(uint64_t k);
  void truthTick(uint64_t k);
  std::array<double, 2> commandedTrackSpeeds(double t);
  /// Body twist from the command profile (advances the segment state machine).
  std::array<double, 2> profileTwist(double t);
  void startSegment(std::size_t i, double t);
  void resyncPlan();

  SimConfig cfg_;
  SimulationSink* sink_{nullptr};
  EventQueue queue_;
  InclinedPlane* plane_{nullptr};
  std::unique_ptr<Physics> physics_;
  std::unique_ptr<Gateway> gateway_;
  std::unique_ptr<CanBus> bus_;
  std::unique_ptr<VibrationSource> vibration_;
  std::unique_ptr<DeviceContext> ctx_;
  std::unique_ptr<ImuDevice> imu_;
  std::unique_ptr<InclinometerDevice> inclinometer_;
  std::array<std::unique_ptr<MotorDriverDevice>, 2> motors_;

  // Drive controller state.
  enum class CommandSource { kProfile, kTwist, kTracks };
  CommandSource source_{CommandSource::kProfile};
  std::array<double, 2> external_cmd_{{0.0, 0.0}};  ///< (v, w) or (v_l, v_r)
  double external_cmd_time_{-1e9};
  std::array<double, 2> track_ref_{{0.0, 0.0}};
  // Command profile state machine.
  std::size_t seg_index_{0};
  double seg_t0_{0.0};
  // Planned pose of the profile: forward/turn segments steer towards the planned corners and
  // headings, so slip and sliding during one segment are corrected in the next one.
  double plan_x_{0.0}, plan_y_{0.0}, plan_psi_{0.0};
  double seg_tx_{0.0}, seg_ty_{0.0};  ///< forward: planned end point
  bool profile_done_{false};
  bool profile_held_{false};
};

}  // namespace crawler_sim
