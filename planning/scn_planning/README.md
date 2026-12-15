<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# scn_planning — CoverageLanes and CleaningPlanner

## Authors and scientific background

- Santiago Tapia-Fernández — current C++20 planner and BPE integration.
- Pedro Espinosa Angulo — preceding Python planner adapted for SHEREC.

The previous planner builds on the work of Marco Andrés Luna Aguirre
([doctoral thesis, 2024](https://doi.org/10.20868/UPM.thesis.83836)).
See the [planning component README](../README.md) for the full contribution
history. The current package is distributed under the BSD 3-Clause License
(see [LICENSE](LICENSE)).

## Contract

`scn_planning/CoverageLanes` consumes `scn_msgs/msg/CoverageRequest` and produces
`scn_msgs/msg/CoverageLanesResult` via the typed BPE Blackboard. It does not depend
on robot pose, mission semantics, control or tools. The input is an ordered,
convex, nondegenerate polygon in a planar XY coordinate system (metres), with a
common finite Z. CW and CCW winding are accepted; a closing vertex and adjacent
coincident vertices are normalized within `geometry_tolerance`. Concave,
self-intersecting, degenerate and non-finite polygons are rejected.
`geometry_msgs/Polygon` uses Point32, so use a local metric frame rather than
large global coordinates when centimetric accuracy matters.

The output copies the entire request header and request ID, with a status and
ordered lanes. All lanes share a reference direction (heading modulo pi); this
is not an execution direction or a prescribed visitation order. Failure results
contain no lanes. `execute()` returns success for a handled request, even if the
request was invalid; inspect the response status. No new sample means no new
response. The boundary and event scheduler use latest-value semantics, so the
client must maintain at most one outstanding request; IDs correlate responses,
not guarantee reliable RPC. Use a client timeout and unique IDs.

## Geometry and coverage

Let `u` be the unit longitudinal direction and `v=(-u.y,u.x)` the normal.
For each polygon vertex p compute its projection onto v; let the range be
[a,b], W=b-a. Effective spacing is `e=working_width*(1-overlap)`.
The algorithm uses N=ceil(W/e) (up to floating-point rounding), with equal
assigned strip width d=W/N. Each lane is centred in its strip. For strip i,
compute the minimum and maximum longitudinal coordinates of the intersection
of the entire polygon with that strip, including its boundary. They define
both endpoints. The intersection extrema come from vertices inside the strip
or analytic intersections of polygon edges with the two strip boundaries.

Under the ideal tool model (symmetric transverse footprint of constant width,
with coverage from the start to the end of each lane), every point belongs to
at least one swept rectangle: its transverse distance is at most d/2 <= e/2
<= working_width/2, and its longitudinal projection lies between the lane
endpoints. This is coverage of the original polygon rather than just its
centreline intersections. Adjacent duplicate normalization and floating-point
arithmetic limit accuracy to the stated numerical tolerances. The longitudinal
extent is based on the assigned strip, not enlarged for overlapping adjacent
strips. Overlap controls transverse spacing; full longitudinal overlap at
oblique boundaries is not guaranteed.

The endpoints may lie outside the requested polygon: it is a cleaning area,
not a robot workspace or obstacle boundary. A future physical validation stage must
check the admissible motion region, tool offset, footprint, clearance and
entry/exit manoeuvres separately. This package does not certify collision
avoidance, physical cleaning coverage or real-time execution.

`min_lanes`: minimize transverse width among all polygon edge headings; for a
convex polygon a minimum-width strip is parallel to an edge. This also minimizes
N for a fixed effective spacing. Minimum width is the secondary criterion when
multiple headings have the same N. `fixed_heading`: use the configured angle
in radians modulo pi. Other criteria are intentionally not implemented.

Complexity: O(V^2 + N*V) for min_lanes, including validation and clipping; storage
O(V+N). Resource limits reject oversized requests before allocating lanes.

## Configuration

`config/coverage_lanes.yaml` runs the standalone request/response example via
`HybridFairScheduler`. In a composed control system, keep planning off the
periodic control worker. No custom ROS node is needed.

| Key | Default | Description |
| --- | --- | --- |
| blackboard_request_input | required | Request label |
| blackboard_lanes_output | required | Result label |
| optimization | min_lanes | min_lanes or fixed_heading |
| overlap | 0.0 | Minimum nominal overlap fraction, [0,1) |
| fixed_heading | 0.0 | radians, only used in fixed_heading |
| geometry_tolerance | 1e-8 | metres, validation tolerance |
| max_vertices | 1024 | maximum input vertex count |
| max_lanes | 10000 | maximum number of lanes |

## Build and tests

First incorporate the three new message files in the separate `scn_msgs`
repository and its existing `rosidl_generate_interfaces` list. The updated CrawlerTarget (maneuver, backward, tool_state) and CrawlerMission
(with uint64 request_id) are required.

### Development with Docker and colcon (Jazzy)

Local development and testing use the Docker-based ROS 2 Jazzy workspace.
The package expects BPE and the updated `scn_msgs` to be available as workspace
packages or in a sourced underlay. The workspace owns its development
configuration and build scripts.

From the workspace root, with the ROS 2 underlay sourced:

```bash
colcon build --packages-up-to scn_planning --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select scn_planning --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --test-result-base build/scn_planning --verbose
```

Building includes workspace dependencies, but testing and reporting are limited
to `scn_planning`. If the workspace provides `tools/do_build.sh`, its selective
test mode can also be used from the workspace root:

```bash
./tools/do_build.sh --test-only --verbose scn_planning
```

### Pixi package distribution

The package-local `pixi.toml` is a publishable package manifest using the
`pixi-build-ros` backend. It is not a development workspace manifest and does
not define build or test tasks. The separate integration workspace manages
channels, dependencies and the environment used to build or consume the Conda
package. Local Docker/colcon development does not require Pixi.

### Standalone geometry (no ROS 2 or BPE)

From the package directory (`scn_planning/`):

```bash
cmake -S . -B build-geometry -G Ninja -DSCN_GEOMETRY_ONLY=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-geometry
ctest --test-dir build-geometry --output-on-failure
```

Tests are numbered, with shared helpers under `test/tools/`. In the ROS build
all five tests use GoogleTest via ament. In the standalone build the first two
use the same test bodies with a lightweight CTest entry point; no external test
framework is required.

- `test_01_geometry`: convexity, degeneracy, duplicates and strip intersections.
- `test_02_coverage_lanes`: exact counts/endpoints, rotation, overlap, fixed
  headings, rejected inputs and coverage samples on varied convex polygons.
- `test_03_coverage_lanes_block`: real typed Blackboard request/response,
  no duplicates, invalid request and recovery.

## Running the standalone BPE example

From the ROS 2 workspace root, source the workspace overlay and start BPE
using the installed example configuration:

```bash
source install/setup.bash
ros2 run block_plugin_engine block_plugin_engine --ros-args \
  -p config_file:="$(ros2 pkg prefix --share scn_planning)/config/coverage_lanes.yaml" \
  -p autostart:=true
```

In another terminal with the same environment and overlay sourced, start:

```bash
ros2 topic echo /coverage/lanes
```

Then publish (coordinates in metres):

```bash
ros2 topic pub --once /coverage/request scn_msgs/msg/CoverageRequest \
  '{header: {frame_id: map}, request_id: 42, working_width: 0.5, area: {points: [{x: 0.0, y: 0.0}, {x: 4.0, y: 0.0}, {x: 3.0, y: 2.0}, {x: 0.0, y: 2.0}]}}'
```

The optional plotting tool `tools/plot_coverage.py` uses a real ROS topic request
and response and draws swept rectangles. It is not part of the production plugin.
With the workspace overlay sourced, run it from the package source directory
instead of the manual `ros2 topic pub` command (requires `rclpy` and Matplotlib):

```bash
python tools/plot_coverage.py --width 0.5 --shape triangle
```

## CleaningPlanner

`config/cleaning_planner.yaml` connects CoverageLanes directly to CleaningPlanner
via typed Blackboard, without a ROS boundary for lanes. It consumes requests on
`/coverage/request` and publishes `scn_msgs/msg/CrawlerMission` on `/cleaning/mission`.
Request ID and header are propagated. Invalid coverage results produce no mission.
Unexpected planning exceptions publish an empty mission (not a partial route).
Consumers must ignore empty missions; the motion controller already does so.

The planner visits lanes in their spatial order (or the reverse), and cleans in
one common heading. Each lane contributes five targets: approach STOP, alignment
PASS, cleaning-start PASS, cleaning-end PASS, exit STOP with backward enabled.
The exit is connected diagonally to the next approach; a final STOP returns
along the last lane. Tool and direction flags describe the outgoing segment;
PASS describes arrival. Pose orientation is identity (controller derives heading).

| Key | Default | Description |
| --- | --- | --- |
| blackboard_lanes_input | required | CoverageLanesResult label |
| blackboard_mission_output | required | CrawlerMission label |
| reverse_direction | false | Exchange lane endpoints |
| reverse_order | false | Reverse lane visitation order |
| exit_distance | 0.20 | Distance after cleaning, metres |
| entry_distance | 0.40 | Minimum approach distance, metres |
| alignment_distance | 0.15 | Initial alignment segment, metres |

All distances must be finite and positive; alignment_distance must be smaller
than entry_distance. When necessary the next approach is extended to preserve a
backward longitudinal component during diagonal return. There is no collision,
workspace or cable model: sufficient surrounding traversable space is assumed.

Both plugins optionally bind `blackboard_diagnostic_output` (std_msgs/msg/String).
Example configurations publish errors on `/coverage/diagnostic` and, for the
full pipeline, `/cleaning/diagnostic`. Diagnostics are best effort; successful
requests do not publish diagnostic messages.

Start the full example instead of the standalone coverage example:

```bash
ros2 run block_plugin_engine block_plugin_engine --ros-args \
  -p config_file:="$(ros2 pkg prefix --share scn_planning)/config/cleaning_planner.yaml" \
  -p autostart:=true
```

From the source package directory in a graphical ROS environment:

```bash
python3 tools/plot_cleaning.py --shape trapezoid --width 0.5
```

The plot uses the actual mission correlated by request ID. It distinguishes
cleaning, backward and forward segments, STOP/PASS and numbered targets. Reported
lengths and heading changes exclude the unknown initial robot approach.

- `test_04_cleaning_planner`: target semantics, all four direction/order choices,
  single lane, adaptive entry and result reuse.
- `test_05_cleaning_planner_block`: direct Blackboard pipeline, request ID,
  error diagnostics, no duplicate mission and recovery.

## Validation status

The standalone core and its tests were compiled and executed with GCC 14.2,
C++20, Ninja and `-Wall -Wextra -Wpedantic -Werror`. The developer has subsequently confirmed full ROS 2/BPE compilation in the
target workspace. The developer confirmed tests 01–03 and the standalone coverage example.
The new cleaning plugin and its ROS 2 tests require validation in that workspace. Conda package construction and publication have not
yet been validated.
