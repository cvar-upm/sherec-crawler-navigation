// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "inertial_odometry_block.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include <pluginlib/class_list_macros.hpp>

#include "details/geometric_integrator.hpp" // shared encoder wrap and sensor mounting

namespace crawler_odometry {
namespace {
std::string required(const bpe::BlockConfig& cfg, const char* key) {
  if (!cfg[key]) throw std::runtime_error(std::string("missing ") + key);
  return cfg[key].as<std::string>();
}
double number(const bpe::BlockConfig& cfg, const char* key, double fallback) {
  return cfg[key] ? cfg[key].as<double>() : fallback;
}
std::array<double, 3> rpy(const bpe::BlockConfig& cfg, const char* key) {
  std::array<double, 3> out{};
  if (cfg[key]) {
    const auto degrees = cfg[key].as<std::array<double, 3>>();
    for (std::size_t i = 0; i < 3; ++i) out[i] = degrees[i] * std::numbers::pi / 180.0;
  }
  return out;
}
double seconds(const builtin_interfaces::msg::Time& stamp) noexcept {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}
}

bpe::BlockResult InertialOdometryBlock::configure(const bpe::BlockConfig& cfg) {
  if (configured_) return bpe::BlockResult::FAILURE;
  try {
    const auto motor1 = required(cfg, "motor1_input");
    const auto motor2 = required(cfg, "motor2_input");
    const auto inclination = required(cfg, "inclinometer_input");
    const auto gyro = required(cfg, "gyro_input");
    const auto output = required(cfg, "state_output");
    const std::array<std::string, 5> labels{motor1, motor2, inclination, gyro, output};
    for (std::size_t i = 0; i < labels.size(); ++i)
      for (std::size_t j = i + 1; j < labels.size(); ++j)
        if (labels[i] == labels[j]) return bpe::BlockResult::FAILURE;

    meters_per_revolution_ = number(cfg, "meters_per_encoder_revolution", 0.00625);
    meters_per_tick_ = meters_per_revolution_ /
                       number(cfg, "ticks_per_revolution", 16384.0);
    motor1_sign_ = number(cfg, "motor1_sign", 1.0);
    motor2_sign_ = number(cfg, "motor2_sign", -1.0);
    min_gravity_projection_ = number(cfg, "min_gravity_projection", 0.2);
    gravity_correction_gain_ = number(cfg, "gravity_correction_gain", 0.08);
    use_inclinometer_ = cfg["use_inclinometer"] ? cfg["use_inclinometer"].as<bool>() : true;
    max_gyro_dt_ = number(cfg, "max_gyro_dt", 0.25);
    encoder_stale_timeout_s_ = number(cfg, "encoder_stale_timeout_s", 0.25);
    gyro_stale_timeout_s_ = number(cfg, "gyro_stale_timeout_s", 0.25);
    initial_yaw_ = number(cfg, "initial_yaw_rad", 0.0);
    world_frame_ = cfg["world_frame"] ? cfg["world_frame"].as<std::string>() : "world";
    base_frame_ = cfg["base_frame"] ? cfg["base_frame"].as<std::string>() : "inertial_base_link";
    inclinometer_rpy_rad_ = rpy(cfg, "inclinometer_rpy_deg");
    imu_rpy_rad_ = rpy(cfg, "imu_rpy_deg");
    if (!(meters_per_tick_ > 0.0) || !std::isfinite(meters_per_tick_) ||
        !(min_gravity_projection_ > 0.0 && min_gravity_projection_ <= 1.0) ||
        !(gravity_correction_gain_ >= 0.0 && gravity_correction_gain_ <= 1.0) ||
        !(max_gyro_dt_ > 0.0) || !std::isfinite(max_gyro_dt_) ||
        !(encoder_stale_timeout_s_ > 0.0) || !std::isfinite(encoder_stale_timeout_s_) ||
        !(gyro_stale_timeout_s_ > 0.0) || !std::isfinite(gyro_stale_timeout_s_) ||
        !std::isfinite(initial_yaw_) ||
        !(motor1_sign_ == 1.0 || motor1_sign_ == -1.0) ||
        !(motor2_sign_ == 1.0 || motor2_sign_ == -1.0) ||
        world_frame_.empty() || base_frame_.empty()) return bpe::BlockResult::FAILURE;
    for (double x : inclinometer_rpy_rad_) if (!std::isfinite(x)) return bpe::BlockResult::FAILURE;
    for (double x : imu_rpy_rad_) if (!std::isfinite(x)) return bpe::BlockResult::FAILURE;

    inputs_.bind(motor1, motor2, inclination, gyro);
    odom_out_.bind(output);
    configured_ = true;
    return bpe::BlockResult::SUCCESS;
  } catch (...) {
    return bpe::BlockResult::FAILURE;
  }
}

bpe::BlockResult InertialOdometryBlock::start() {
  if (!configured_) return bpe::BlockResult::FAILURE;
  integrator_.reset(initial_yaw_);
  motor1_ = {};
  motor2_ = {};
  have_motor_pair_ = have_gyro_stamp_ = have_stamp_ = false;
  angular_velocity_ = 0.0;
  running_ = true;
  return bpe::BlockResult::SUCCESS;
}

bpe::BlockResult InertialOdometryBlock::stop() {
  running_ = false;
  return bpe::BlockResult::SUCCESS;
}

bpe::BlockResult InertialOdometryBlock::cleanup() {
  running_ = false;
  return bpe::BlockResult::SUCCESS;
}

bpe::ExecutionResult InertialOdometryBlock::execute() {
  if (!running_) return bpe::ExecutionResult::FAILURE;
  try {
    // Keep all four observations reserved while computing this cycle's state.
    // Each sample remains stable; this is not an atomic multi-topic timestamp.
    auto data = inputs_.read_access();
    const auto& motor1_data = data.get<0>();
    const auto& motor2_data = data.get<1>();
    const auto& inclination_data = data.get<2>();
    const auto& gyro_data = data.get<3>();

    // Track the newest sensor acquisition stamp without allowing a late/old
    // message to move the odometry timestamp backwards.
    const auto update_stamp = [this](const builtin_interfaces::msg::Time& stamp) {
      if (!have_stamp_ || seconds(stamp) > seconds(last_stamp_)) {
        last_stamp_ = stamp;
        have_stamp_ = true;
      }
    };

    if (gyro_data.has_new_value()) {
      const auto& in = gyro_data.value();
      const auto body = details::sensor_to_body({in.x, in.y, in.z}, imu_rpy_rad_);
      const double time = seconds(in.header.stamp);
      if (std::isfinite(body[2])) {
        if (have_gyro_stamp_) {
          const double dt = time - seconds(gyro_stamp_);
          if (dt > 0.0 && dt <= max_gyro_dt_)
            integrator_.integrate_gyro(body[2], dt);
        }
        if (!have_gyro_stamp_ || time > seconds(gyro_stamp_)) {
          gyro_stamp_ = in.header.stamp;
          have_gyro_stamp_ = true;
          angular_velocity_ = body[2];
        }
      }
      update_stamp(in.header.stamp);
    }
    if (use_inclinometer_ && inclination_data.has_new_value()) {
      const auto& in = inclination_data.value();
      const std::array<double, 3> direction{
          std::sin(in.x), std::sin(in.y), std::sin(in.z)};
      integrator_.correct_gravity(
          details::sensor_to_body(direction, inclinometer_rpy_rad_),
          min_gravity_projection_, gravity_correction_gain_);
      update_stamp(in.header.stamp);
    }

    bool changed1 = false, changed2 = false;
    std::int64_t delta1 = 0, delta2 = 0;
    if (motor1_data.has_new_value()) {
      const auto& in = motor1_data.value();
      const double time = seconds(in.header.stamp);
      if (!motor1_.valid || time > seconds(motor1_.stamp)) {
        if (motor1_.valid) delta1 = details::encoder_delta(in.raw_ticks, motor1_.ticks);
        motor1_.ticks = in.raw_ticks;
        motor1_.stamp = in.header.stamp;
        motor1_.valid = true;
        // Sensor RPM -> motor shaft rad/s -> longitudinal track m/s.
        const double v = motor1_sign_ * in.angular_velocity *
                         meters_per_revolution_ /
                         (2.0 * std::numbers::pi);
        if (std::isfinite(v)) motor1_.velocity = v;
        changed1 = true;
      }
      update_stamp(in.header.stamp);
    }
    if (motor2_data.has_new_value()) {
      const auto& in = motor2_data.value();
      const double time = seconds(in.header.stamp);
      if (!motor2_.valid || time > seconds(motor2_.stamp)) {
        if (motor2_.valid) delta2 = details::encoder_delta(in.raw_ticks, motor2_.ticks);
        motor2_.ticks = in.raw_ticks;
        motor2_.stamp = in.header.stamp;
        motor2_.valid = true;
        const double v = motor2_sign_ * in.angular_velocity *
                         meters_per_revolution_ /
                         (2.0 * std::numbers::pi);
        if (std::isfinite(v)) motor2_.velocity = v;
        changed2 = true;
      }
      update_stamp(in.header.stamp);
    }
    if (motor1_.valid && motor2_.valid) {
      if (!have_motor_pair_) {
        have_motor_pair_ = true;
      } else if (changed1 || changed2) {
        integrator_.integrate_tracks(
            motor2_sign_ * static_cast<double>(delta2) * meters_per_tick_,
            motor1_sign_ * static_cast<double>(delta1) * meters_per_tick_);
      }
    }
    if (have_motor_pair_ && have_gyro_stamp_ && have_stamp_) publish();
    return bpe::ExecutionResult::SUCCESS;
  } catch (...) {
    return bpe::ExecutionResult::FAILURE;
  }
}

void InertialOdometryBlock::publish() {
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
  // Use sensor acquisition timestamps to expire stale velocities.
  const double now = seconds(last_stamp_);
  const auto recent = [now](const builtin_interfaces::msg::Time& stamp, double max_age) {
    const double age = now - seconds(stamp);
    return age >= 0.0 && age <= max_age;
  };
  const double v1 = motor1_.valid && recent(motor1_.stamp, encoder_stale_timeout_s_)
                      ? motor1_.velocity : 0.0;
  const double v2 = motor2_.valid && recent(motor2_.stamp, encoder_stale_timeout_s_)
                      ? motor2_.velocity : 0.0;
  msg.twist.twist.linear.x = 0.5 * (v1 + v2);
  msg.twist.twist.angular.z = have_gyro_stamp_ &&
      recent(gyro_stamp_, gyro_stale_timeout_s_) ? angular_velocity_ : 0.0;
}

}  // namespace crawler_odometry

PLUGINLIB_EXPORT_CLASS(crawler_odometry::InertialOdometryBlock, bpe::IBlockPlugin)
