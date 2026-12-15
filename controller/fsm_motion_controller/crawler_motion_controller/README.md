<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# crawler_motion_controller

Initial C++20 ROS 2 package providing a **single BPE timer block**, not a ROS 2 node.

## Authors and development history

- **Santiago Tapia-Fernández** — design and implementation of the current
  FSM-based motion controller and its integration with the Block Plugin Engine (BPE).
- **Pedro Espinosa Angulo** and **Irene Fernández Albares** — contributions to
  earlier implementations of the crawler motion controller within SHEREC.

The current controller builds on the experience acquired in those earlier
developments. This package is distributed under the BSD 3-Clause License
(see [LICENSE](LICENSE)).

## Integration

- BPE plugin: `crawler_motion_controller/MotionControllerBlock`
- `blackboard_odometry_input`: `nav_msgs/msg/Odometry` (example: `estimated_state`)
- `blackboard_input`: `scn_msgs/msg/CrawlerMission`
- `blackboard_output`: `geometry_msgs/msg/Twist` (example: `crawler/cmd_vel`)
- `blackboard_tool_state_output`: `std_msgs/msg/UInt8` (example: `crawler/tool_state`)
- Timer interval `20ms` in the example; keep `tick_s` synchronized with this interval.

`scn_msgs` is an external ROS 2 package. `CrawlerMission` has `header` and `targets`. `CrawlerTarget` has `uint8 maneuver` (`PASS=1`), `bool backward`, `uint8 tool_state` (`CUTTING=1`, `CLEANING=2`) and `geometry_msgs/Pose pose`. The flags belong to separate fields.

Use `colcon build --packages-select crawler_motion_controller` within a workspace with BPE and `scn_msgs` installed.

## Control design

Internal graph FSM (adjacency list with polymorphic guard objects):
`INITIALIZED`, `START`, `ROTATE`, `TARGET`, `LINE`, `TERMINAL`, `PASS`, `STOP`, `EMERGENCY`.

- `ROTATE`: fixed-direction angular movement with predictive deceleration.
- `TARGET`: proportional distance and angle control (integral and derivative zero for now).
- `LINE`: orientation and lateral weighted control, smooth cubic `tanh` lateral response and lateral-deviation supervision.
- `TERMINAL`: current heading frozen upon entry; angular command zero; braking to projected target plane.
- `PASS`: process target immediately, update tool state and direction and advance without stopping.
- `STOP`: process target at rest and route back through START or INITIALIZED.
- `EMERGENCY`: zero both velocity commands, all tools off, discard mission; hold for configured `emergency_hold_s`, then return to INITIALIZED. **Reset is not automatic resumption.**

The `maneuver` field determines the arrival behavior: PASS means no stop; not PASS means stop. The `backward` and `tool_state` fields are applied on target completion and persist until the next target is completed. All tool-state bits are forwarded unchanged; the controller does not interpret individual tools. When the last target is completed, the mission is cleared and both tool state and direction are reset. The first segment starts forward with all tools off.

Incoming new mission is accepted only in INITIALIZED. New missions received mid-flight are ignored (not queued). There is no cancel/ack input in this version. The producer must publish a fresh mission once the controller is idle; a retained blackboard value is not automatically replayed after emergency recovery.

## Important integration and safety limitations

- All parameters in the example are illustrative; update them from actual robot response before enabling motion or tool operation.
- The block uses planar (`x`, `y`, `yaw`) motion. Input odometry must use an appropriate common planar frame, with body-frame `twist.linear.x` and `twist.angular.z`. There is currently no frame-transform logic.
- Tool enable is just the published `std_msgs/UInt8` state; physical tool actuators must independently enforce their own interlocks. The output type and target message layout are incompatible with the previous interface.
- The emergency timeout is *only* a time to return to idle. It is not a safety acknowledgement or confirmation of hardware safe state.
- Graph guard priority is adjacency order. New action triggers and additional geometric safety checks need manual validation.
- `PASS` reorientation while already moving is not forced into an in-place rotation: START only selects ROTATE when speed is near zero. Otherwise TARGET applies in-motion angular corrections. Whether a planner should reject such a path remains a policy decision.
- A long enough final approach is assumed. Short moves, pose jump events, sharp PASS corners and motion feasibility require manual validation.
