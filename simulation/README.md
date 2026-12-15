<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# crawler_simulator

Simulator of a magnetic tracked crawler on a ship hull plate (floor, wall or any inclination),
with the sensor and CAN timing behaviour of the real robot. It produces the same sensor streams
as the hardware plus the ground truth, for developing and evaluating state estimators.
The motor reporting policy is a modelling assumption; see [Motor feedback at standstill](#motor-feedback-at-standstill).

ROS 2 Humble, C++17. The core is ROS independent.

## Authorship and license

**Author:** Guanliang Li.

The software is distributed under the BSD 3-Clause License (see [LICENSE](scn_sim_core/LICENSE)).

## Features

- **Dynamics**: skid-steer tracks on an inclined plate, LuGre friction (anisotropic: sideways
  `lateral_friction_ratio` of the along-track friction), magnetic adhesion, gearbox losses
  (`gear_efficiency`), track slip and gravity-driven sliding; friction / adhesion patches per
  scenario, blended over `patch_edge` at their boundaries. Contact and drive defaults are
  calibrated to the recordings (turning in place, climbing and descending currents, parked hold);
  only mu * N is identifiable from them.
- **Sensors**: IMU (gyro + accel), SCL3300-style inclinometer (angles and acceleration frames
  from one sample), two motor drivers (encoder counts and speed, current, voltage; the speed a
  window mean updated on the driver's own cycle and held, as recorded); mounting, noise,
  resolution, filtering and track-speed-dependent vibration as measured in the recordings.
- **Timing**: per-device clocks, CANopen TPDOs (on-change / event timer / inhibit time), CAN
  bus arbitration and a gateway that stamps and forwards the frames, including stale-content races.
- **Ground truth**: pose, twist, slip labels and per-measurement timing (sample time vs. stamp).
- **Command profile**: scripted straight / turn / pause / open-loop segments in the yaml.
- **Configuration**: one `default.yaml` plus scenario overlays; unknown keys are rejected.

## Packages

| Package                | Content                                                                      |
| ---------------------- | ---------------------------------------------------------------------------- |
| `scn_sim_core`     | Simulation library, `crawler_sim_cli` (offline, CSV output), config, tests   |
| `scn_sim_msgs`     | Truth and status messages; control services (observations use `scn_msgs`)    |
| `scn_sim_ros`      | `crawler_sim_node`, `crawler_goal_follower`, launch file, URDF, rviz configs |
| `scn_rviz_plugins` | rviz panel: pause / step / reset / teleport, plate angle, friction, adhesion |

## Build

This repository is the `src` folder of a colcon workspace:

```bash
cd crawler_simulator            # workspace root
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select scn_sim_core && colcon test-result --verbose
```

## Usage

### ROS (real time, rviz)

```bash
ros2 launch scn_sim_ros sim.launch.xml
```

| Argument      | Default           | Meaning                                                                                 |
| ------------- | ----------------- | --------------------------------------------------------------------------------------- |
| `config`      | `default.yaml`    | base configuration (name in `scn_sim_core/config` or path)                          |
| `scenario`    | `none`            | overlay from `config/scenarios` (name or path)                                          |
| `view`        | `world`           | `world`: gravity down; `hull`: plate as ground, "2D Goal Pose" drives the robot         |
| `rviz`        | `true`            | start rviz                                                                              |
| `rtf`         | `1.0`             | real-time factor                                                                        |
| `seed`        | `-1`              | random seed, -1 = from config                                                           |
| `start_after` | `/estimator/odom` | hold the command profile until the first Odometry on this topic; `none` = start at once |

With the default `start_after`, the robot stands still until an estimator publishes; run the
simulator alone with `start_after:=none`.

Topics:

| Topic                                      | Type                              |                                           |
| ------------------------------------------ | --------------------------------- | ----------------------------------------- |
| `crawler/imu/gyro_raw`                     | `scn_msgs/CrawlerAngularVelocity` | IMU gyroscope                             |
| `crawler/imu/accel_raw`                    | `scn_msgs/CrawlerAcceleration`    | IMU accelerometer                         |
| `crawler/inclinometer/angles_raw`          | `scn_msgs/CrawlerInclination`     | inclinometer angles                       |
| `crawler/inclinometer/accel_raw`           | `scn_msgs/CrawlerAcceleration`    | inclinometer acceleration                 |
| `crawler/motor1/raw`, `crawler/motor2/raw` | `scn_msgs/CrawlerMotor`           | motor 1 (right track), motor 2 (left)     |
| `crawler/status`                           | `scn_msgs/CrawlerStatus`          | gateway connection (always connected)     |
| `truth/odom`, `truth/slip`, `truth/timing` |                                   | ground truth (not available on the robot) |
| `sim/status`, `markers`, `/clock`          |                                   | status, visualisation, simulated time     |
| `cmd_vel` / `track_velocities` (in)        | `Twist` / `Float64MultiArray`     | drive; overrides the command profile      |

Services: `sim/pause`, `sim/step`, `sim/reset` (reloads the yaml), `sim/teleport`,
`sim/set_surface`, `sim/set_contact`.

The observations follow the `scn_msgs` standard and are converted exactly like
`crawler_tcp_interface`'s receiver does on the robot: `gateway_timestamp_ms` is the gateway time in
whole milliseconds (the only time the robot gives), `header.stamp` the host arrival (simulated time;
use `use_sim_time:=true`). There is no gateway sequence. Each motor is reported on its own topic
according to the reporting policy described below; currents are in mA, voltages in mV. Parameters:
`meters_per_encoder_revolution`, `meters_per_rpm_revolution` (default 0.00625, as
`crawler_tcp_interface/config/config_draft.yaml`) and `motor1_side` (default `right`). The raw
gateway output with its sequence, 0.1 ms stamps and TPDO flags is only in the `obs_*.csv` of
`crawler_sim_cli`, for the truth analysis.

`cmd_vel` takes the robot's command path (`cmd_vel_interface: gateway`, default): the twist goes through
`crawler_tcp_interface`'s `CrawlerSenderBlock` conversion (`scn_sim_ros/gateway_command.hpp`):
v1 = v + w B/2 (motor 1, right), v2 = v - w B/2 (motor 2, mirrored), rpm1 = v1 60 / m, rpm2 = -v2 60 / m,
clamped to +-max_rpm and truncated to whole rpm; the drivers turn the rpm back into track speeds. As the
sender, it is sent every `sender_period` and holds the last twist (no command timeout). Parameters:
`sender_track_width_m` (0.796, the sender's `track_width_m`, not the simulator's track separation),
`sender_max_rpm` (2999), `sender_period` (0.1 s), with `meters_per_rpm_revolution` and `motor1_side`.
`cmd_vel_interface: ideal` applies the twist at once with the simulator's track separation and stops after
`drive.command_timeout`. `track_velocities` always drives the tracks directly (and stops the sender).

### Motor feedback at standstill

**Modelling assumption, pending validation on the physical crawler.** According to the
manufacturer's information, motor data are transmitted on change. We expect that measurement
noise (particularly current and voltage, even when encoder counts and speed are unchanged)
will often cause transmissions at or near the nominal rate. This is a working hypothesis,
not evidence that each individual encoder TPDO is transmitted periodically by the real
motor driver.

For navigation development, both `default.yaml` and `controller_test.yaml` configure
the encoder TPDO with `on_change: true`, `event_timer: 0.1` s, `check_rate: 10.0` Hz
and `inhibit_time: 0.1` s. This deliberately ensures recurring encoder feedback even
at standstill (nominally 10 Hz; sampling and clock jitter affect the actual rate).
Change-only CAN behaviour remains available for experiments by setting the encoder
`event_timer` to zero, while keeping `on_change: true`.

At the ROS gateway boundary, the `motor_report_on` node parameter defaults to
`always`: every received combined motor observation publishes each motor with
valid encoder data, even when the values are unchanged. `encoder` (publish only
on changed counts or speed) and `any` (also on changed currents or voltages) are
alternative experimental modes. Combined status messages can carry the last encoder
sample; publishing one is not evidence that a new encoder measurement has occurred.

Continuous feedback avoids a startup dependency cycle: odometry needs initial
motor data for both tracks, while the controller (and, with `start_after`, the
simulation command profile) waits for odometry before moving. Filtering unchanged
motor data can leave the odometry uninitialized if it starts after the initial
reports. Verify stationary, startup and moving telemetry on the real crawler
before treating this simulation policy as a validated description of its hardware.

### Offline (faster than real time)

```bash
crawler_sim_cli -c default.yaml -c scenarios/wall_slide.yaml --seed 7 --duration 60 --out out/run1
```

Writes `truth_state.csv`, `truth_timing.csv` and `obs_*.csv` (one per sensor stream) to the
output directory. Later `-c` files override earlier ones.

### Scenarios

| Scenario      |                                                                  |
| ------------- | ---------------------------------------------------------------- |
| `floor_ideal` | horizontal floor, delay-free communication (baseline)            |
| `wall_slide`  | adhesion drop on a vertical wall, robot slides down while parked |
| `wet_patch`   | single-track slip on a low-friction strip while turning          |

New scenarios are yaml files in `scn_sim_core/config/scenarios` that override parts of
`default.yaml`; the comments in `default.yaml` document every parameter.
