<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# MPC Motion Controller

Model predictive motion control for SHEREC Crawler Navigation (SCN).

- `scn_mpc_controller`: model predictive controller.
- `scn_mpc_controller_plugins`: integration with the Block Plugin Engine
  (BPE) and ROS message adapters.

## Mission and tool interface

The plugin accepts `scn_msgs/msg/CrawlerMission` using the same target
semantics as the FSM motion controller: `maneuver & PASS` means continuous
arrival, otherwise stop. The `backward` flag and the complete eight-bit
`tool_state` mask apply to the segment leaving the target. The first segment
starts forward with all tools off. The numerical MPC core does not interpret
individual tool bits.

Configure the logical tool output with `blackboard_tool_state_output`
(default example: `crawler/tool_state`); its type is `std_msgs/msg/UInt8`.
The example ROS boundary publishes `/crawler/tool_state`. The output is zero
when idle, completed, stopped or in emergency, including on invalid control
output. Physical tool actuators must provide their own interlocks.

## Authorship and license

**Author:** Guanliang Li (both packages).

The packages are distributed under the BSD 3-Clause License; see
[scn_mpc_controller/LICENSE](scn_mpc_controller/LICENSE) and
[scn_mpc_controller_plugins/LICENSE](scn_mpc_controller_plugins/LICENSE).
