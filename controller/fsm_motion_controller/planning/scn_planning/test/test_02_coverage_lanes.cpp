// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_planning/coverage_lanes.hpp"
#include "tools/test_support.hpp"
#include "tools/test_entry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

using namespace scn_planning;
using namespace scn_planning::test;

namespace {
void run() {
  auto p = rectangle(6, 3);
  auto r = generate_coverage_lanes(p, 0.5);
  require(r.status==Status::Success && r.lanes.size()==6, "wrong minimum lane count");
  for (std::size_t i=0; i<r.lanes.size(); ++i) {
    const auto& lane = r.lanes[i];
    near(lane.start.x, 0); near(lane.end.x, 6);
    near(lane.start.y, (i+0.5)*0.5); near(lane.end.y, lane.start.y);
  }
  check_coverage(p,r.lanes,0.5);
  p = transform(p, 0.47, {12,-7});
  r = generate_coverage_lanes(p, 0.5);
  require(r.status==Status::Success && r.lanes.size()==6, "rotated rectangle count");
  check_coverage(p,r.lanes,0.5);
  std::reverse(p.begin(),p.end());
  r = generate_coverage_lanes(p,0.5);
  require(r.status==Status::Success && r.lanes.size()==6, "CW rotated rectangle count");
  check_coverage(p,r.lanes,0.5);
  CoverageOptions options;
  options.optimization=Optimization::FixedHeading;
  p={{0,0},{4,0},{0,2}};
  r=generate_coverage_lanes(p,0.5,options);
  require(r.status==Status::Success && r.lanes.size()==4,"triangle count");
  for (std::size_t i=0; i<4; ++i) {
    near(r.lanes[i].start.x,0);
    near(r.lanes[i].end.x,4-static_cast<double>(i));
    near(r.lanes[i].start.y,(i+0.5)*0.5);
  }
  check_coverage(p,r.lanes,0.5);
  options.fixed_heading=std::numbers::pi_v<double>/2;
  p=rectangle(6,3);
  r=generate_coverage_lanes(p,0.5,options);
  require(r.status==Status::Success && r.lanes.size()==12,"fixed heading ignored");
  check_coverage(p,r.lanes,0.5);
  options={}; options.overlap=0.2;
  r=generate_coverage_lanes(p,0.5,options);
  require(r.status==Status::Success && r.lanes.size()==8,"overlap count");
  for (std::size_t i=1;i<r.lanes.size();++i)
    require(r.lanes[i].start.y-r.lanes[i-1].start.y<=0.4+1e-10,"overlap violated");
  check_coverage(p,r.lanes,0.5);
  p=rectangle(2,0.1); r=generate_coverage_lanes(p,0.5);
  require(r.status==Status::Success && r.lanes.size()==1,"narrow area");
  check_coverage(p,r.lanes,0.5);
  p={{0,0},{4,0},{3,2},{1,2}};
  r=generate_coverage_lanes(p,0.5); require(r.status==Status::Success,"trapezoid failed");
  check_coverage(p,r.lanes,0.5);
  // Deterministic convex polygons inscribed in ellipses, varied orientation and width.
  for (int k=0;k<30;++k) {
    p.clear(); const int n=3+k%9;
    for (int i=0;i<n;++i) {
      double a=2*std::numbers::pi_v<double>*i/n;
      p.push_back({(2.0+k*0.1)*std::cos(a), (0.5+k*0.03)*std::sin(a)});
    }
    p=transform(p,k*0.173,{10,-20});
    r=generate_coverage_lanes(p,0.13+k*0.013);
    require(r.status==Status::Success,"convex polygon failed");
    check_coverage(p,r.lanes,0.13+k*0.013);
  }
  p=rectangle(4,2);
  for (double width : {0.0,-0.5,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})
    require(generate_coverage_lanes(p,width).status==Status::InvalidWorkingWidth,"bad width accepted");
  require(generate_coverage_lanes({{0,0},{1,0},{0.5,0.2},{1,1},{0,1}},0.5).status==Status::InvalidPolygon,"concave accepted");
  options={};options.max_lanes=1;
  require(generate_coverage_lanes(p,0.5,options).status==Status::PlanningError,"lane limit ignored");
  options={};options.max_vertices=3;
  require(generate_coverage_lanes(p,0.5,options).status==Status::PlanningError,"vertex limit ignored");
  options={};options.overlap=1;
  require(!valid_options(options),"invalid overlap accepted");
}
}
SCN_TEST_ENTRY(CoverageLanes, GeometryAndCoverage, run)
