// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "motion_controller_block.hpp"
#include "details/helpers.hpp"
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <pluginlib/class_list_macros.hpp>

namespace crawler_motion_controller {
using details::yaw_from;
bpe::BlockResult MotionControllerBlock::configure(const bpe::BlockConfig& cfg) {
  if(configured_) return bpe::BlockResult::FAILURE;
  try {
    const auto required=[&cfg](const char* name)->std::string {
      if(!cfg[name])throw std::runtime_error(std::string("missing ")+name);
      return cfg[name].as<std::string>();
    };
    const auto get=[&cfg](const char* name,double fallback)->double {
      return cfg[name]?cfg[name].as<double>():fallback;
    };
    auto& p=ctx_.param;
#define READ_PARAM(field) p.field=get(#field,p.field)
    READ_PARAM(tick_s); READ_PARAM(nominal_speed); READ_PARAM(max_reverse_speed);
    READ_PARAM(max_angular_speed); READ_PARAM(rotation_accel); READ_PARAM(linear_brake);
    READ_PARAM(angular_brake); READ_PARAM(response_delay); READ_PARAM(rotate_threshold);
    READ_PARAM(rotation_tolerance); READ_PARAM(stopped_linear_tolerance);
    READ_PARAM(stopped_angular_tolerance); READ_PARAM(approach_entry_margin);
    READ_PARAM(line_entry_distance); READ_PARAM(line_entry_angle);
    READ_PARAM(arrival_tolerance); READ_PARAM(target_linear_kp);
    READ_PARAM(target_angular_kp); READ_PARAM(target_large_angle);
    READ_PARAM(line_angular_kp); READ_PARAM(line_heading_weight);
    READ_PARAM(line_lateral_weight); READ_PARAM(line_lateral_scale);
    READ_PARAM(line_heading_deadzone); READ_PARAM(line_max_heading_offset);
    READ_PARAM(line_max_angular_speed); READ_PARAM(line_critical_error);
    READ_PARAM(line_large_error); READ_PARAM(line_nonrecovering_s);
    READ_PARAM(line_recovery_improvement); READ_PARAM(max_odom_age_s);
    READ_PARAM(emergency_hold_s);
#undef READ_PARAM
    if(p.tick_s<=0||p.linear_brake<=0||p.angular_brake<=0||p.line_lateral_scale<=0||
       p.max_odom_age_s<=0||p.emergency_hold_s<=0||p.nominal_speed<=0||
       p.max_reverse_speed<=0||p.max_angular_speed<=0||p.line_max_angular_speed<=0||
       p.line_critical_error<=p.line_large_error||p.response_delay<0)
       return bpe::BlockResult::FAILURE;
    const std::string odom=required("blackboard_odometry_input");
    const std::string mission=required("blackboard_input");
    const std::string velocity=required("blackboard_output");
    const std::string tool_state=required("blackboard_tool_state_output");
    if(odom==mission||odom==velocity||odom==tool_state||mission==velocity||
       mission==tool_state||velocity==tool_state) return bpe::BlockResult::FAILURE;
    odom_in_.bind(odom);
    mission_in_.bind(mission);
    velocity_out_.bind(velocity);
    tool_state_out_.bind(tool_state);
    configured_=true;
    return bpe::BlockResult::SUCCESS;
  } catch (...) {return bpe::BlockResult::FAILURE;}
}
bpe::BlockResult MotionControllerBlock::start() {
  if(!configured_)return bpe::BlockResult::FAILURE;
  fsm_.reset(ctx_);
  running_=true; mission_seen_=false; odom_seen_=false; odom_received_=false;
  publish();
  return bpe::BlockResult::SUCCESS;
}
bpe::BlockResult MotionControllerBlock::stop() {
  running_=false; ctx_.cmd_v=0;ctx_.cmd_w=0;ctx_.tool_state=0;
  if(configured_)publish();
  return bpe::BlockResult::SUCCESS;
}
bpe::BlockResult MotionControllerBlock::cleanup() {
  running_=false;ctx_.clear_mission();
  return bpe::BlockResult::SUCCESS;
}
bpe::ExecutionResult MotionControllerBlock::execute() {
  if(!running_)return bpe::ExecutionResult::FAILURE;
  try {
    const auto now=std::chrono::steady_clock::now();
    {
      auto data=odom_in_.read_access();
      if(data.has_new_value()) {
        ctx_.odom=data.value();
        last_odom_at_=now;
        odom_received_=true;
      }
    }
    if(odom_received_) {
      const auto& pose=ctx_.odom.pose.pose;
      ctx_.x=pose.position.x;ctx_.y=pose.position.y;
      ctx_.yaw=yaw_from(pose.orientation);
      ctx_.v_actual=ctx_.odom.twist.twist.linear.x;
      ctx_.omega_actual=ctx_.odom.twist.twist.angular.z;
      ctx_.odom_available=std::isfinite(ctx_.x)&&std::isfinite(ctx_.y)&&
        std::isfinite(ctx_.yaw)&&std::isfinite(ctx_.v_actual)&&
        std::isfinite(ctx_.omega_actual)&&
        std::chrono::duration<double>(now-last_odom_at_).count()<=ctx_.param.max_odom_age_s;
    } else ctx_.odom_available=false;
    {
      auto data=mission_in_.read_access();
      if(data.has_new_value()) {
        // New missions are only accepted while idle; no implicit replacement/cancel.
        if(fsm_.current()==State::Initialized && !ctx_.has_target() &&
           !data.value().targets.empty()) {
          mission_=data.value();
          ctx_.mission=&mission_;ctx_.target_index=0;
        }
        mission_seen_=true;
      }
    }
    if(!ctx_.odom_available && fsm_.current()!=State::Initialized &&
       fsm_.current()!=State::Emergency)ctx_.emergency_requested=true;
    ctx_.update_geometry();
    fsm_.tick(ctx_);
    if(ctx_.has_target())ctx_.update_geometry();
    publish();
    return bpe::ExecutionResult::SUCCESS;
  } catch (...) {
    ctx_.cmd_v=0;ctx_.cmd_w=0;ctx_.tool_state=0;
    publish();
    return bpe::ExecutionResult::FAILURE;
  }
}
void MotionControllerBlock::publish() noexcept {
  try {
    {
      auto out=velocity_out_.write_access();
      auto& msg=out.value();
      msg=geometry_msgs::msg::Twist{};
      msg.linear.x=ctx_.cmd_v;
      msg.angular.z=ctx_.cmd_w;
    }
    {
      auto out=tool_state_out_.write_access();
      out.value().data=ctx_.tool_state;
    }
  } catch (...) {
    // Best effort: an exception in the Blackboard output cannot be recovered here.
  }
}


} // namespace crawler_motion_controller

PLUGINLIB_EXPORT_CLASS(crawler_motion_controller::MotionControllerBlock, bpe::IBlockPlugin)
