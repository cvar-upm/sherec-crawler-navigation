// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "fsm.hpp"
#include "helpers.hpp"
#include "lambda_guard.hpp"
#include "idle_mode.hpp"
#include "start_mode.hpp"
#include "rotate_mode.hpp"
#include "target_mode.hpp"
#include "line_mode.hpp"
#include "terminal_mode.hpp"
#include "pass_mode.hpp"
#include "stop_mode.hpp"
#include "emergency_mode.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <utility>

namespace crawler_motion_controller {
using details::wrap;
using details::heading;
using details::stop_distance;
void Fsm::add(State source, State dest, std::unique_ptr<Transition> guard) {
  const auto* ptr=guard.get(); guards_.push_back(std::move(guard));
  adjacent_[static_cast<std::size_t>(source)].push_back({ptr,dest});
}
Fsm::Fsm() {
  const auto idx=[](State s){ return static_cast<std::size_t>(s); };
  modes_[idx(State::Initialized)]=std::make_unique<IdleMode>();
  modes_[idx(State::Start)]=std::make_unique<StartMode>();
  modes_[idx(State::Rotate)]=std::make_unique<RotateMode>();
  modes_[idx(State::Target)]=std::make_unique<TargetMode>();
  modes_[idx(State::Line)]=std::make_unique<LineMode>();
  modes_[idx(State::Terminal)]=std::make_unique<TerminalMode>();
  modes_[idx(State::Pass)]=std::make_unique<PassMode>();
  modes_[idx(State::Stop)]=std::make_unique<StopMode>();
  modes_[idx(State::Emergency)]=std::make_unique<EmergencyMode>();
  const auto guard=[](auto f){return std::make_unique<LambdaGuard>(f);};
  add(State::Initialized,State::Start,guard([](const Context& c){return c.has_target()&&c.odom_available;}));
  add(State::Start,State::Initialized,guard([](const Context& c){return !c.has_target();}));
  add(State::Start,State::Rotate,guard([](const Context& c){
    return c.has_target() && std::abs(wrap(heading(c)-c.yaw))>c.param.rotate_threshold &&
           std::abs(c.v_actual)<c.param.stopped_linear_tolerance;
  }));
  add(State::Start,State::Target,guard([](const Context& c){return c.has_target();}));
  add(State::Rotate,State::Target,guard([](const Context& c){return c.mode_complete;}));
  add(State::Target,State::Terminal,guard([](const Context& c){
    if(!c.has_target() || c.target_is_pass())return false;
    const double projected=std::max(0.0,c.along);
    const double v=std::abs(c.v_actual);
    return projected<=stop_distance(v,c.param.linear_brake,c.param.response_delay)+c.param.approach_entry_margin;
  }));
  add(State::Target,State::Line,guard([](const Context& c){
    return c.target_is_pass() && c.along<=c.param.line_entry_distance &&
           std::abs(wrap(heading(c)-c.yaw))<=c.param.line_entry_angle;
  }));
  add(State::Line,State::Pass,guard([](const Context& c){
    return c.target_is_pass() && c.along<=0;
  }));
  add(State::Line,State::Terminal,guard([](const Context& c){
    return c.has_target()&&!c.target_is_pass()&&
      c.along<=stop_distance(std::abs(c.v_actual),c.param.linear_brake,c.param.response_delay)+c.param.approach_entry_margin;
  }));
  add(State::Terminal,State::Stop,guard([](const Context& c){return c.mode_complete;}));
  add(State::Pass,State::Line,guard([](const Context& c){
    return c.has_target() && std::abs(wrap(heading(c)-c.yaw))<=c.param.line_entry_angle;
  }));
  add(State::Pass,State::Start,guard([](const Context& c){return c.has_target();}));
  add(State::Pass,State::Initialized,guard([](const Context& c){return !c.has_target();}));
  add(State::Stop,State::Start,guard([](const Context& c){return c.has_target();}));
  add(State::Stop,State::Initialized,guard([](const Context& c){return !c.has_target();}));
  add(State::Emergency,State::Initialized,guard([](const Context& c){
    return std::chrono::duration<double>(std::chrono::steady_clock::now()-c.emergency_since).count()
       >=c.param.emergency_hold_s;
  }));
}
void Fsm::change(State next, Context& c) noexcept {
  modes_[static_cast<std::size_t>(current_)]->exit(c);
  current_=next;
  modes_[static_cast<std::size_t>(current_)]->enter(c);
}
void Fsm::reset(Context& c) noexcept {current_=State::Initialized; c.clear_mission(); c.cmd_v=0; c.cmd_w=0;}
void Fsm::tick(Context& c) noexcept {
  if(c.emergency_requested && current_!=State::Emergency) change(State::Emergency,c);
  // Decision-only states can traverse several edges within one activation.
  for(int i=0;i<5;++i) {
    const auto& list=adjacent_[static_cast<std::size_t>(current_)];
    State destination=current_;
    for(const auto& edge:list) {
      if(edge.guard->evaluate(c)) {destination=edge.destination;break;}
    }
    if(destination==current_)break;
    change(destination,c);
    c.update_geometry();
    if(current_!=State::Start && current_!=State::Pass && current_!=State::Stop)break;
  }
  modes_[static_cast<std::size_t>(current_)]->update(c);
  if(c.emergency_requested && current_!=State::Emergency) change(State::Emergency,c);
  // Allow motion-dependent completion guard to transition on this tick.
  if(current_==State::Rotate || current_==State::Terminal) {
    for(const auto& edge:adjacent_[static_cast<std::size_t>(current_)]) {
      if(edge.guard->evaluate(c)) {change(edge.destination,c);break;}
    }
  }
  if(current_==State::Emergency) { c.cmd_v=0;c.cmd_w=0;c.tool_state=0; }
}


} // namespace crawler_motion_controller
