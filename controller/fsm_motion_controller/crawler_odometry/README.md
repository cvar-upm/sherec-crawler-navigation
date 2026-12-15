<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# crawler_odometry

BPE plugins for simple crawler odometry. V1: `crawler_odometry/GeometricOdometryBlock`.
This package is intended to live beside `crawler_motion_controller` in the same repository.
No headers are exported; `src/details` contains the reusable, ROS-independent geometry.

## Authors and development history

- Santiago Tapia-Fernández
- Pedro Espinosa Angulo
- Irene Fernández Albares

The current BPE-based odometry package was developed by Santiago Tapia-Fernández
and builds on previous odometry developments carried out within SHEREC by
the authors.

This package is distributed under the BSD 3-Clause License
(see [LICENSE](LICENSE)).

## V1 mathematical model

- `CrawlerMotor.raw_ticks` is an **absolute signed int32 counter** on the motor shaft.
  A modular delta corrects one signed 32-bit wrap. Track conversion is
  `delta_ticks * (meters_per_encoder_revolution / ticks_per_revolution)`.
- Motor 1 is assumed to drive the right track, motor 2 the left. Signs are
  configurable. Position is integrated using `ds=(ds_L+ds_R)/2` and the midpoint
  of the preceding integrated heading and current heading.
- `CrawlerInclination` contains `asin(specific_force_axis / |specific_force|)`
  *for each sensor axis*, **not Euler roll/pitch/yaw**. We reconstruct the
  specific-force direction using `sin` of each angle, rotate it into the body
  with `inclinometer_rpy_deg`, and compare its XY projection with the first valid
  observation. This yields **relative yaw**, initialized with `initial_yaw_rad`.
- No encoder-derived yaw, dynamic prediction, Kalman filtering or IMU is used.
  The implementation assumes longitudinal displacement approximates robot
  translation and neglects lateral motion, as appropriate to this first baseline.
- The heading is observable only if gravity has a sufficient projection onto
  the crawler's body XY plane. In `floor_ideal` yaw is unobservable: **test on a
  vertical-wall scenario** or use V2 with a gyroscope. When unobservable, the
  estimator holds its last orientation and does not initialize from invalid data.
- All frame coordinates are **relative to the initial robot pose**. The frame
  name is configurable; selecting `world` does *not* give a globally registered
  world pose. The initial inclination is used only for the relative yaw origin.

## Known limitations and safety

- `Odometry.twist.twist.linear.x` and `.angular.z` are NaN deliberately: V1 does
  not estimate reliable velocities. **Do not feed V1 straight into the motion
  controller** until an explicit velocity-estimation policy is implemented.
- Covariance fields are left at their ROS zero defaults: no calibrated
  uncertainty estimate is claimed. They must not be interpreted as certainty.
- `header.stamp` is copied from the latest received observation, because the
  block does not own an ROS clock. Inputs may arrive asynchronously or have
  gateway time jitter. It does not affect position integration in this version.
- The Blackboard single-value inputs may miss intermediate motor messages
  if more than one is received between executions. For lossless integration
  either run faster than the input rate or use a windowed motor input adapter.
- The simulator's physical sprocket conversion (~0.00502655 m/rev) currently
  disagrees with the ROS reporting default (0.00625 m/rev). The 0.00625 value
  below is only a placeholder matching the current ROS topic conversion.
- On a wall, gravity-based heading becomes unreliable under significant
  accelerations; V2 is intended to fuse the gyro to bridge these disturbances.

## Configuration

See `config/geometric_odometry_blocks.yaml` for a **fragment** containing BPE
input boundaries, the V1 plugin and the odometry output boundary. Merge its
`blocks` entries into an existing BPE YAML; do not run the file as a complete
BPE configuration unless the engine accepts omitted scheduler settings.

Plugin inputs: `motor1_input`, `motor2_input`, `inclinometer_input`; output:
`state_output` (Blackboard labels). Configurable parameters are `ticks_per_revolution`,
`meters_per_encoder_revolution`, `motor1_sign`, `motor2_sign`,
`inclinometer_rpy_deg`, `min_gravity_projection`, `initial_yaw_rad`,
`world_frame`, `base_frame`.

Build in an existing Jazzy workspace: `colcon build --packages-select crawler_odometry`.

## V2: InertialOdometryBlock

V2 is an **independent** BPE plugin with the same encoder geometry as V1 and
an additional `gyro_input` (`scn_msgs/msg/CrawlerAngularVelocity`). Its
odometry output uses the separate `inertial_state` label and `/inertial/odom`
example topic. See `config/inertial_odometry_blocks.yaml`.

- Transform gyroscope XYZ from its mounting frame into the robot body using
  `imu_rpy_deg`; integrate **body Z angular velocity**, not the wheel difference.
- Calculate `dt` from consecutive `header.stamp` values of newly received gyro
  observations. Ignore nonpositive steps and steps exceeding `max_gyro_dt`.
- With gravity projected sufficiently into the robot XY plane, anchor the first
  inclinometer bearing to the current gyroscope-based yaw and apply a
  complementary correction with `gravity_correction_gain` to each later
  valid inclinometer observation. On horizontal surfaces there is no gravity
  yaw correction: the gyro heading drifts over time.
- Integrate encoder distance using the midpoint of the last integrated yaw and
  the newly fused yaw; never derive yaw from encoder difference.
- `twist.linear.x` uses the mean signed track speed converted from the motor
  sensor's `angular_velocity` using `meters_per_encoder_revolution`.
  Encoder ticks remain the source for accumulated displacement.
- `twist.angular.z` uses the IMU gyroscope's body-Z rate, not motor RPM differences.
- `encoder_stale_timeout_s` and `gyro_stale_timeout_s` expire sensor velocities
  using header acquisition timestamps. Expired readings yield zero velocity;
  this is a temporary approximation, not a validated standstill observation.
- Read all inputs together through `MultiConsumer`; the reservations remain
  held throughout the update (stable samples, not atomic simultaneous capture).
- This is deliberately a first approximation: no IMU bias estimation, sensor
  delay compensation, interpolation, or lossless motor buffering. The BPE
  single-value inputs may skip intermediate gyro observations, in which case
  numerical yaw integration loses accuracy; a windowed input adapter would be
  needed for strict sample preservation.
- `initial_yaw_rad` chooses the relative yaw origin; it does not register the
  pose in simulator/world coordinates. The IMU/body mounting must be verified.
- `use_inclinometer: false` disables the gravity-heading correction in V2,
  leaving heading determined by gyroscope integration alone. The inclinometer
  input remains configured but is not read. `inclinometer_rpy_deg` already
  defines the sensor-to-body mounting rotation when enabled.
- `gravity_correction_gain` is a **per-observation gain**, not a time-constant.
  Choose it according to the nominal inclinometer publication rate.
