// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <algorithm>
#include <cmath>

namespace crawler_sim_ros
{

/// Go-to-pose controller for a skid-steer crawler on the hull plate (ROS independent).
///
/// Problems of the naive "turn to the goal, drive, then turn to the goal yaw" law on a wall:
///  - close to the goal the bearing jumps around for tiny position errors, so the robot keeps
///    turning in place and never closes the last centimetres;
///  - turning in place on a wall makes the robot slide downhill (the uphill track slips), so
///    the final alignment pushes it away from the goal again.
/// This controller avoids both:
///  1. Pre-goal: first drive to a point `approach_distance` behind the goal along the goal yaw,
///     then drive straight in. It arrives already (almost) aligned, so the final in-place turn
///     is small.
///  2. Near the target it never turns in place: it drives along the projection of the error on
///     the heading and is allowed to reverse.
///  3. After the final alignment the position is checked again; if the robot slid away it
///     re-approaches (a limited number of times).
class GoalController
{
public:
  struct Params
  {
    double max_linear_speed{0.25};
    double max_angular_speed{0.8};
    double k_linear{0.8};
    double k_angular{2.0};
    double position_tolerance{0.03};
    double yaw_tolerance{0.05};
    double approach_distance{0.4};   ///< pre-goal distance behind the goal [m]
    double near_radius{0.2};         ///< no turning in place inside this radius [m]
    double turn_in_place_angle{0.6}; ///< outside near_radius: turn in place above this bearing error
    double reposition_tolerance{0.08};
    int max_repositions{3};
  };

  enum class Phase { kIdle, kPreGoal, kGoal, kAlign };

  struct Command
  {
    double v{0.0};
    double w{0.0};
  };

  GoalController() = default;
  explicit GoalController(const Params& p) : p_(p) {}

  void setGoal(double x, double y, double yaw, double robot_x, double robot_y)
  {
    gx_ = x;
    gy_ = y;
    gyaw_ = yaw;
    repositions_ = 0;
    // Pre-goal point behind the goal, unless we are already close or already on the approach line.
    px_ = gx_ - p_.approach_distance * std::cos(gyaw_);
    py_ = gy_ - p_.approach_distance * std::sin(gyaw_);
    const double bearing = std::atan2(gy_ - robot_y, gx_ - robot_x);
    const double dist = std::hypot(gx_ - robot_x, gy_ - robot_y);
    const bool on_line = std::abs(wrap(bearing - gyaw_)) < 0.3;
    phase_ = (dist < 2.0 * p_.approach_distance || on_line) ? Phase::kGoal : Phase::kPreGoal;
  }

  void cancel() { phase_ = Phase::kIdle; }
  Phase phase() const { return phase_; }
  bool active() const { return phase_ != Phase::kIdle; }

  Command update(double x, double y, double yaw)
  {
    Command cmd;
    if (phase_ == Phase::kIdle) {
      return cmd;
    }
    const bool pre = phase_ == Phase::kPreGoal;
    const double tx = pre ? px_ : gx_;
    const double ty = pre ? py_ : gy_;
    const double dist = std::hypot(tx - x, ty - y);

    if (phase_ == Phase::kPreGoal && dist < 3.0 * p_.position_tolerance) {
      phase_ = Phase::kGoal;
      return update(x, y, yaw);
    }
    if (phase_ == Phase::kGoal && dist < p_.position_tolerance) {
      phase_ = Phase::kAlign;
    }
    if (phase_ == Phase::kAlign) {
      const double goal_dist = std::hypot(gx_ - x, gy_ - y);
      const double yaw_err = wrap(gyaw_ - yaw);
      if (std::abs(yaw_err) < p_.yaw_tolerance) {
        if (goal_dist > p_.reposition_tolerance && repositions_ < p_.max_repositions) {
          ++repositions_;  // slid away while turning: approach again
          phase_ = Phase::kGoal;
          return update(x, y, yaw);
        }
        phase_ = Phase::kIdle;
        return cmd;
      }
      cmd.w = std::clamp(p_.k_angular * yaw_err, -p_.max_angular_speed, p_.max_angular_speed);
      return cmd;
    }

    const double bearing_err = wrap(std::atan2(ty - y, tx - x) - yaw);
    const double speed = std::min(p_.max_linear_speed, p_.k_linear * dist);
    if (dist > p_.near_radius) {
      cmd.v = std::abs(bearing_err) > p_.turn_in_place_angle ? 0.0 : speed * std::cos(bearing_err);
      cmd.w = p_.k_angular * bearing_err;
    } else {
      // Close: drive along the error projected on the heading (reverse if the target is behind)
      // and only gently correct the heading towards the target line.
      const bool behind = std::abs(bearing_err) > kHalfPi;
      const double heading_err = behind ? wrap(bearing_err - kPi) : bearing_err;
      cmd.v = speed * std::cos(bearing_err);
      cmd.w = 0.5 * p_.k_angular * heading_err * std::min(1.0, dist / p_.near_radius);
    }
    cmd.w = std::clamp(cmd.w, -p_.max_angular_speed, p_.max_angular_speed);
    return cmd;
  }

  static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

private:
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr double kHalfPi = 0.5 * kPi;

  Params p_;
  Phase phase_{Phase::kIdle};
  double gx_{0.0}, gy_{0.0}, gyaw_{0.0};
  double px_{0.0}, py_{0.0};
  int repositions_{0};
};

}  // namespace crawler_sim_ros
