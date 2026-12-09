// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "cleaning_planner_block.hpp"
#include "coverage_lanes_block.hpp"
#include "tools/test_support.hpp"
#include "tools/test_entry.hpp"

using namespace scn_planning;
using namespace scn_planning::test;
using Request = scn_msgs::msg::CoverageRequest;
using Lanes = scn_msgs::msg::CoverageLanesResult;
using Mission = scn_msgs::msg::CrawlerMission;
using Diagnostic = std_msgs::msg::String;

namespace {
void run() {
  CoverageLanesBlock coverage;
  CleaningPlannerBlock cleaning;
  bpe::TypedProducer<Request> writer;
  bpe::TypedConsumer<Mission> reader;
  bpe::TypedConsumer<Diagnostic> coverage_diag, cleaning_diag;
  writer.bind("scn.test05.request");
  reader.bind("scn.test05.mission");
  coverage_diag.bind("scn.test05.coverage_diag");
  cleaning_diag.bind("scn.test05.cleaning_diag");
  bpe::BlockConfig cfg;
  cfg["blackboard_request_input"] = "scn.test05.request";
  cfg["blackboard_lanes_output"] = "scn.test05.lanes";
  cfg["blackboard_diagnostic_output"] = "scn.test05.coverage_diag";
  require(coverage.configure(cfg) == bpe::BlockResult::SUCCESS, "coverage configure");
  bpe::BlockConfig cleaning_cfg;
  cleaning_cfg["blackboard_lanes_input"] = "scn.test05.lanes";
  cleaning_cfg["blackboard_mission_output"] = "scn.test05.mission";
  cleaning_cfg["blackboard_diagnostic_output"] = "scn.test05.cleaning_diag";
  require(cleaning.configure(cleaning_cfg) == bpe::BlockResult::SUCCESS, "cleaning configure");
  const auto tick = [&] {
    require(coverage.execute() == bpe::ExecutionResult::SUCCESS, "coverage execute");
    require(cleaning.execute() == bpe::ExecutionResult::SUCCESS, "cleaning execute");
  };
  const auto send = [&](std::uint64_t id, double width) {
    auto out = writer.write_access();
    auto& msg = out.value();
    msg = Request{};
    msg.header.frame_id = "map";
    msg.request_id = id;
    msg.working_width = width;
    for (auto p : rectangle(4, 2)) {
      auto& point = msg.area.points.emplace_back();
      point.x = static_cast<float>(p.x); point.y = static_cast<float>(p.y);
    }
  };
  tick();
  { auto in = reader.read_access(); require(!in.has_new_value(), "spurious mission"); }
  send(42, 0.5); tick();
  {
    auto in = reader.read_access();
    require(in.has_new_value() && in.value().request_id == 42 &&
            in.value().targets.size() == 21, "wrong mission");
  }
  { auto in = coverage_diag.read_access(); require(!in.has_new_value(), "spurious diagnostic"); }
  tick();
  { auto in = reader.read_access(); require(!in.has_new_value(), "duplicate mission"); }
  send(43, -1.0); tick();
  { auto in = reader.read_access(); require(!in.has_new_value(), "invalid request published mission"); }
  {
    auto in = coverage_diag.read_access();
    require(in.has_new_value() && in.value().data.find("43") != std::string::npos, "missing diagnostic");
  }
  { auto in = cleaning_diag.read_access(); require(!in.has_new_value(), "duplicate diagnostic"); }
  send(44, 2.0); tick();
  {
    auto in = reader.read_access();
    require(in.has_new_value() && in.value().request_id == 44 &&
            in.value().targets.size() == 6, "recovery failed");
  }
  // Inject a malformed successful result through a separate input to exercise
  // the exception path, without violating the single-producer contract.
  CleaningPlannerBlock exceptional;
  bpe::TypedProducer<Lanes> bad_writer;
  bpe::TypedConsumer<Mission> bad_reader;
  bpe::TypedConsumer<Diagnostic> bad_diag;
  bad_writer.bind("scn.test05.bad_lanes");
  bad_reader.bind("scn.test05.bad_mission");
  bad_diag.bind("scn.test05.bad_diag");
  bpe::BlockConfig bad_cfg;
  bad_cfg["blackboard_lanes_input"] = "scn.test05.bad_lanes";
  bad_cfg["blackboard_mission_output"] = "scn.test05.bad_mission";
  bad_cfg["blackboard_diagnostic_output"] = "scn.test05.bad_diag";
  require(exceptional.configure(bad_cfg) == bpe::BlockResult::SUCCESS, "exception configure");
  {
    auto out = bad_writer.write_access();
    auto& value = out.value();
    value = Lanes{};
    value.request_id = 45;
    value.status = Lanes::SUCCESS;
    value.lanes.resize(1); // zero-length lane
  }
  require(exceptional.execute() == bpe::ExecutionResult::SUCCESS, "exception not handled");
  {
    auto in = bad_reader.read_access();
    require(in.has_new_value() && in.value().request_id == 45 && in.value().targets.empty(),
            "exception must publish an empty mission");
  }
  {
    auto in = bad_diag.read_access();
    require(in.has_new_value() && in.value().data.find("45") != std::string::npos,
            "missing exception diagnostic");
  }
}
}
SCN_TEST_ENTRY(CleaningPlannerBlock, Pipeline, run)
