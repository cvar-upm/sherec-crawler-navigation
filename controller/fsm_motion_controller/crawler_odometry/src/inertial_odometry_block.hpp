// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <block_plugin_engine/iblock_plugin.hpp>
#include <block_plugin_engine/itimer_block.hpp>
#include <block_plugin_engine/typed_blackboard.hpp>
#include <scn_msgs/msg/crawler_angular_velocity.hpp>
#include <scn_msgs/msg/crawler_inclination.hpp>
#include <scn_msgs/msg/crawler_motor.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "details/inertial_integrator.hpp"

namespace crawler_odometry
{

class InertialOdometryBlock final : public bpe::IBlockPlugin, public bpe::ITimerBlock
{
public:
  bpe::BlockResult configure(const bpe::BlockConfig & config) override;
  bpe::BlockResult start() override;
  bpe::BlockResult stop() override;
  bpe::BlockResult cleanup() override;
  bpe::ExecutionResult execute() override;

private:
  struct Motor
  {
    bool valid{false};
    std::int32_t ticks{0};
    double velocity{0.0};
    builtin_interfaces::msg::Time stamp{};
  };

  bpe::MultiConsumer<
    scn_msgs::msg::CrawlerMotor,
    scn_msgs::msg::CrawlerMotor,
    scn_msgs::msg::CrawlerInclination,
    scn_msgs::msg::CrawlerAngularVelocity>
    inputs_;
  bpe::TypedProducer<nav_msgs::msg::Odometry> odom_out_;

  details::InertialIntegrator integrator_;
  Motor motor1_{}, motor2_{};
  bool have_motor_pair_{false};
  bool have_gyro_stamp_{false};
  bool have_stamp_{false};
  bool configured_{false};
  bool running_{false};
  builtin_interfaces::msg::Time gyro_stamp_{};
  builtin_interfaces::msg::Time last_stamp_{};
  double angular_velocity_{0.0};

  double meters_per_tick_{0.00625 / 16384.0};
  double meters_per_revolution_{0.00625};
  double motor1_sign_{1.0};
  double motor2_sign_{-1.0};
  double min_gravity_projection_{0.2};
  double gravity_correction_gain_{0.08};
  bool use_inclinometer_{true};
  double max_gyro_dt_{0.25};
  double encoder_stale_timeout_s_{0.25};
  double gyro_stale_timeout_s_{0.25};
  double initial_yaw_{0.0};
  std::array<double, 3> inclinometer_rpy_rad_{};
  std::array<double, 3> imu_rpy_rad_{};
  std::string world_frame_{"world"};
  std::string base_frame_{"inertial_base_link"};

  void publish();
};

}  // namespace crawler_odometry
