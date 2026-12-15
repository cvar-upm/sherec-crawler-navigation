// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "geometric_odometry_block.hpp"

#include <cmath>
#include <numbers>
#include <limits>
#include <stdexcept>
#include <string>

#include <pluginlib/class_list_macros.hpp>

namespace crawler_odometry {
namespace {
std::string required(const bpe::BlockConfig& cfg, const char* key) {
  if (!cfg[key]) throw std::runtime_error(std::string("missing ") + key);
  return cfg[key].as<std::string>();
}

double number(const bpe::BlockConfig& cfg, const char* key, double fallback) {
  return cfg[key] ? cfg[key].as<double>() : fallback;
}
}

bpe::BlockResult GeometricOdometryBlock::configure(const bpe::BlockConfig& cfg) {
  if (configured_) return bpe::BlockResult::FAILURE;
  try {
    const auto motor1 = required(cfg, "motor1_input");
    const auto motor2 = required(cfg, "motor2_input");
    const auto inclination = required(cfg, "inclinometer_input");
    const auto output = required(cfg, "state_output");
    if (motor1 == motor2 || motor1 == inclination || motor1 == output ||
        motor2 == inclination || motor2 == output || inclination == output)
      return bpe::BlockResult::FAILURE;

    meters_per_tick_ = number(cfg, "meters_per_encoder_revolution", 0.00625) /
                       number(cfg, "ticks_per_revolution", 16384.0);
    motor1_sign_ = number(cfg, "motor1_sign", 1.0);
    motor2_sign_ = number(cfg, "motor2_sign", -1.0);
    min_gravity_projection_ = number(cfg, "min_gravity_projection", 0.2);
    initial_yaw_ = number(cfg, "initial_yaw_rad", 0.0);
    world_frame_ = cfg["world_frame"] ? cfg["world_frame"].as<std::string>() : "world";
    base_frame_ = cfg["base_frame"] ? cfg["base_frame"].as<std::string>() : "estimated_base_link";
    if (cfg["inclinometer_rpy_deg"]) {
      const auto rpy = cfg["inclinometer_rpy_deg"].as<std::array<double, 3>>();
      for (std::size_t i = 0; i < 3; ++i)
        inclinometer_rpy_rad_[i] = rpy[i] * std::numbers::pi / 180.0;
    }
    if (!(meters_per_tick_ > 0.0) || !std::isfinite(meters_per_tick_) ||
        !(min_gravity_projection_ > 0.0 && min_gravity_projection_ <= 1.0) ||
        !std::isfinite(initial_yaw_) ||
        !(motor1_sign_ == 1.0 || motor1_sign_ == -1.0) ||
        !(motor2_sign_ == 1.0 || motor2_sign_ == -1.0) ||
        world_frame_.empty() || base_frame_.empty()) return bpe::BlockResult::FAILURE;
    for (double r : inclinometer_rpy_rad_) if (!std::isfinite(r)) return bpe::BlockResult::FAILURE;

    motor1_in_.bind(motor1);
    motor2_in_.bind(motor2);
    inclination_in_.bind(inclination);
    odom_out_.bind(output);
    configured_ = true;
    return bpe::BlockResult::SUCCESS;
  } catch (...) {
    return bpe::BlockResult::FAILURE;
  }
}

bpe::BlockResult GeometricOdometryBlock::start() {
  if (!configured_) return bpe::BlockResult::FAILURE;
  integrator_.reset(initial_yaw_);
  motor1_ = {};
  motor2_ = {};
  have_motor_pair_ = false;
  have_stamp_ = false;
  running_ = true;
  return bpe::BlockResult::SUCCESS;
}

bpe::BlockResult GeometricOdometryBlock::stop() {
  running_ = false;
  return bpe::BlockResult::SUCCESS;
}

bpe::BlockResult GeometricOdometryBlock::cleanup() {
  running_ = false;
  return bpe::BlockResult::SUCCESS;
}

bpe::ExecutionResult GeometricOdometryBlock::execute() {
  if (!running_) return bpe::ExecutionResult::FAILURE;
  try {
    {
      auto data = inclination_in_.read_access();
      if (data.has_new_value()) {
        const auto& in = data.value();
        // SCL3300 XYZ angles are asin(force_component / |force|), NOT Euler RPY.
        const std::array<double, 3> direction{
            std::sin(in.x), std::sin(in.y), std::sin(in.z)};
        integrator_.update_specific_force(
            details::sensor_to_body(direction, inclinometer_rpy_rad_),
            min_gravity_projection_);
        last_stamp_ = in.header.stamp;
        have_stamp_ = true;
      }
    }
    bool changed1 = false;
    bool changed2 = false;
    std::int64_t delta1 = 0;
    std::int64_t delta2 = 0;
    {
      auto data = motor1_in_.read_access();
      if (data.has_new_value()) {
        const auto& in = data.value();
        if (motor1_.valid) delta1 = details::encoder_delta(in.raw_ticks, motor1_.ticks);
        motor1_.ticks = in.raw_ticks;
        motor1_.valid = true;
        changed1 = true;
        last_stamp_ = in.header.stamp;
        have_stamp_ = true;
      }
    }
    {
      auto data = motor2_in_.read_access();
      if (data.has_new_value()) {
        const auto& in = data.value();
        if (motor2_.valid) delta2 = details::encoder_delta(in.raw_ticks, motor2_.ticks);
        motor2_.ticks = in.raw_ticks;
        motor2_.valid = true;
        changed2 = true;
        last_stamp_ = in.header.stamp;
        have_stamp_ = true;
      }
    }
    if (motor1_.valid && motor2_.valid) {
      if (!have_motor_pair_) {
        have_motor_pair_ = true;
        // The first pair is the origin; do not integrate partial initial deltas.
      } else if (changed1 || changed2) {
        // In the gateway default, motor1 drives right and motor2 drives left.
        const double right_m = motor1_sign_ * static_cast<double>(delta1) * meters_per_tick_;
        const double left_m = motor2_sign_ * static_cast<double>(delta2) * meters_per_tick_;
        integrator_.integrate(left_m, right_m);
      }
    }
    // Never publish a fictitious pose while inclination is unobservable.
    if (integrator_.has_heading() && have_motor_pair_ && have_stamp_) publish();
    return bpe::ExecutionResult::SUCCESS;
  } catch (...) {
    return bpe::ExecutionResult::FAILURE;
  }
}

void GeometricOdometryBlock::publish() {
  auto out = odom_out_.write_access();
  auto& msg = out.value();
  msg = nav_msgs::msg::Odometry{};
  msg.header.stamp = last_stamp_;
  msg.header.frame_id = world_frame_;
  msg.child_frame_id = base_frame_;
  const auto& pose = integrator_.pose();
  msg.pose.pose.position.x = pose.x;
  msg.pose.pose.position.y = pose.y;
  msg.pose.pose.orientation.z = std::sin(pose.yaw / 2.0);
  msg.pose.pose.orientation.w = std::cos(pose.yaw / 2.0);
  // V1 has no reliable velocity estimate. Report NaN explicitly rather than
  // inventing zero motion: consumers must not treat twist as measured velocity.
  const double missing = std::numeric_limits<double>::quiet_NaN();
  msg.twist.twist.linear.x = missing;
  msg.twist.twist.angular.z = missing;
  // Covariances are not identified for this baseline; they are not provided.
}

}  // namespace crawler_odometry

PLUGINLIB_EXPORT_CLASS(crawler_odometry::GeometricOdometryBlock, bpe::IBlockPlugin)
