<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# SCN MSGs

This is the package for holding the ROS2 messages for the interfaces of
the SHEREC Crawler Navigation.

## Authors

- Santiago Tapia-Fernández
- Julián Camilo Giraldo Castro
- Guanliang Li

This package is distributed under the BSD 3-Clause License (see `LICENSE`).

## Message definitions

ROS 2 message definitions for crawler observations and connection status.

The observation messages contain direct measurements converted to SI, rather
than odometry or estimated state. The Blackboard may use separate labels for
BMI088 acceleration and gyroscope, SCL3300 acceleration and tilt, and each motor.

`gateway_timestamp_ms` is the timestamp supplied by the gateway (milliseconds
since boot) and is **not guaranteed** to be the acquisition time of the CAN
measurement. `received_stamp` is a host reception timestamp, not a substitute
for the sensor timestamp.

`CrawlerMotor.raw_ticks` uses `int32` to match the protobuf declaration. The
physical counter is reported as nonnegative; its overflow behavior has not
been established. No unwrapping, overflow compensation, or odometry is implied.

The state message is observational: it does not define commands for reconnecting,
resubscribing, or logging in. Those operations may be introduced separately.

Build in a ROS 2 workspace with `colcon build --packages-select `.

## SCN planning messages

This message are the interface for the planification:

```text
  "msg/CoverageRequest.msg"
  "msg/CoverageLane.msg"
  "msg/CoverageLanesResult.msg"
```

