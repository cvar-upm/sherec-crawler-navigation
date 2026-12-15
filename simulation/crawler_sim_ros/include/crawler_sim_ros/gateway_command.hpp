// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

namespace crawler_sim_ros
{

/// The real robot's command path, ROS independent: a twist -> crawler_tcp_interface's CrawlerSenderBlock -> the
/// gateway's VelocityCommand (motor1_rpm, motor2_rpm) -> the motor drivers' speed loops.
///
/// twistToRpm is CrawlerSenderBlock::execute(): v1 = v + w B/2 (motor 1, right track), v2 = v - w B/2 (motor 2,
/// left track, mounted mirrored: its rpm is -v2), rpm = v 60 / meters_per_rpm_revolution, clamped to +-max_rpm and
/// truncated to an integer. B is the sender's track_width_m (0.796 m), not the simulator's track separation, so a
/// twist turns the simulated crawler as much as the real one.
/// rpmToTracks is the drivers' side: the track speeds that the two rpm targets ask for.
class GatewayCommand
{
public:
  struct Params
  {
    double track_width_m{0.796};               ///< CrawlerSenderBlock track_width_m (effective track separation)
    double meters_per_rpm_revolution{0.00625}; ///< CrawlerSenderBlock meters_per_rpm_revolution
    std::uint32_t max_rpm{2999};               ///< CrawlerSenderBlock max_rpm
    bool motor1_right{true};                   ///< gateway motor 1 drives the right track
  };

  GatewayCommand() = default;
  explicit GatewayCommand(const Params& p) : p_(p) {}

  const Params& params() const { return p_; }

  /// [motor1_rpm, motor2_rpm] as sent to the gateway.
  std::array<std::int32_t, 2> twistToRpm(double linear, double angular) const
  {
    const double v1 = linear + angular * p_.track_width_m / 2.0;
    const double v2 = linear - angular * p_.track_width_m / 2.0;
    const double factor = 60.0 / p_.meters_per_rpm_revolution;
    return {toRpm(v1 * factor), toRpm(-v2 * factor)};
  }

  /// [v_left, v_right] [m/s] the motor drivers run for [motor1_rpm, motor2_rpm].
  std::array<double, 2> rpmToTracks(const std::array<std::int32_t, 2>& rpm) const
  {
    const double motor1 = rpm[0] * p_.meters_per_rpm_revolution / 60.0;
    const double motor2 = -rpm[1] * p_.meters_per_rpm_revolution / 60.0;
    return p_.motor1_right ? std::array<double, 2>{motor2, motor1} : std::array<double, 2>{motor1, motor2};
  }

private:
  std::int32_t toRpm(double rpm) const
  {
    const double bound = static_cast<double>(p_.max_rpm);
    return static_cast<std::int32_t>(std::clamp(rpm, -bound, bound));
  }

  Params p_;
};

}  // namespace crawler_sim_ros
