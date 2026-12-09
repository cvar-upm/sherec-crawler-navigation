// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "coverage_lanes_block.hpp"
#include "tools/test_support.hpp"
#include "tools/test_entry.hpp"
#include <cstdint>

using namespace scn_planning;
using namespace scn_planning::test;
using Request = scn_msgs::msg::CoverageRequest;
using Result = scn_msgs::msg::CoverageLanesResult;

namespace {
void run() {
  CoverageLanesBlock block;
  bpe::TypedProducer<Request> writer;
  bpe::TypedConsumer<Result> reader;
  writer.bind("scn.test03.request");
  reader.bind("scn.test03.result");
  bpe::BlockConfig cfg;
  cfg["blackboard_request_input"]="scn.test03.request";
  cfg["blackboard_lanes_output"]="scn.test03.result";
  require(block.configure(cfg)==bpe::BlockResult::SUCCESS,"configure failed");
  require(block.execute()==bpe::ExecutionResult::SUCCESS,"empty execute failed");
  { auto in=reader.read_access(); require(!in.has_new_value(),"spurious response"); }
  const auto request = [&](std::uint64_t id,double width) {
    auto out=writer.write_access();
    auto& msg=out.value(); msg=Request{};
    msg.header.frame_id="map"; msg.header.stamp.sec=12;
    msg.request_id=id; msg.working_width=width;
    for (auto p: rectangle(4,2)) {
      auto& point=msg.area.points.emplace_back();
      point.x=static_cast<float>(p.x); point.y=static_cast<float>(p.y); point.z=1.0F;
    }
  };
  request(42,0.5);
  require(block.execute()==bpe::ExecutionResult::SUCCESS,"planning failed");
  {
    auto in=reader.read_access(); const auto& r=in.value();
    require(in.has_new_value() && r.request_id==42 && r.status==Result::SUCCESS,"wrong response");
    require(r.header.frame_id=="map" && r.header.stamp.sec==12,"header lost");
    require(r.lanes.size()==4,"wrong lane count"); near(r.lanes[0].start.z,1);
  }
  require(block.execute()==bpe::ExecutionResult::SUCCESS,"duplicate tick failed");
  { auto in=reader.read_access(); require(!in.has_new_value(),"duplicate response"); }
  request(43,-1);
  require(block.execute()==bpe::ExecutionResult::SUCCESS,"invalid request not answered");
  {
    auto in=reader.read_access(); const auto& r=in.value();
    require(in.has_new_value() && r.request_id==43 && r.status==Result::INVALID_WORKING_WIDTH && r.lanes.empty(),"bad error response");
  }
  request(44,0.5);
  require(block.execute()==bpe::ExecutionResult::SUCCESS,"recovery failed");
  { auto in=reader.read_access(); require(in.has_new_value() && in.value().request_id==44 && in.value().status==Result::SUCCESS,"recovery response"); }
}
}
SCN_TEST_ENTRY(CoverageLanesBlock, RequestResponse, run)
