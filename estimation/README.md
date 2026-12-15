<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# crawler_estimator

EKF state estimator for the hull crawler, run as BlockPluginEngine (BPE) plugins. Inputs are
the sensor topics of the robot / `crawler_simulator`; output is the estimated pose on the hull.

ROS 2 Humble, C++17.

## Authorship and license

**Author:** Guanliang Li.

The software is distributed under the BSD 3-Clause License (see [LICENSE](scn_estimator_core/LICENSE)).

## Features

- State: hull position (x, y), yaw, forward speed and acceleration, yaw rate, gyro bias, hull
  inclination.
- Measurements: gyro, motor encoders, inclinometer as full specific force (`specific_force`,
  default: acceleration-aware, vibration-dependent noise, chi-square gate) or gravity direction
  only (`angles`), and the IMU accelerometer as a second specific force (`imu_accelerometer`,
  its bias calibrated while standing).
- Process noise as continuous white noise densities: the uncertainty does not depend on how
  often the filter predicts (i.e. on the sensor rates).
- Skid-steer model error: the encoder yaw-rate noise grows with the turn rate
  (`slip_yaw_rate_ratio`), so the yaw rate comes from the gyro when turning; the slide while
  turning on a slope is not modelled, only position noise per turned angle (`turn_slide_std` * sin^2(inclination)).
- Slip estimation (`slip_estimator`): every slip estimator outputs per track a slip
  probability and the slip velocity mean and variance; the filter uses ground speed = track
  speed - slip velocity. `filter` (default): IMM over grip / slip of each track; `detector`:
  threshold detector. Frozen baselines: `docs/slip_baseline.md`, `docs/m9_slip_baseline.md` (before
  M9). Logs `SLIP of the ... track` / `slip over`. The filter keeps the gyro, accelerometer and
  state by sampling time (`history_span`); `time_source: model` runs it at the sampling times of the
  delay model (gateway stamp - PDF mean, its online sample ids), `oracle` (offline) at the true ones of
  the timing oracle: an estimate at a track sample, with the gyro window and the accelerometer speed
  change up to it and the state at each accelerometer sample. The default
  `gateway` uses the gateway stamps. Its own encoder noise (`encoder_std`, not the manager's
  `motor_rpm_std`); with both tracks slipping, `common_slip_std` widens the output along the common
  slip, which only the (aliased) accelerometer speed changes show. Tracks slower than `slide_speed`
  while the accelerometer is not quiet (a stop impact, or a slide with standing tracks) do not
  confirm grip: `standing_slide_std` widens the output the same way.
- Estimator backend (`estimator_backend`): `sequential_ekf` (default), or `fixed_lag`: the
  current state plus clones of the last 200 ms (`fixed_lag`). A measurement updates the state at
  its sampling time, the two tracks separately:
  - with a delay PDF from the delay model: the hypotheses in groups of at most `collapse_span` (time
    order), one update per group at its mean time with the group's time spread as noise (the mixture
    of close hypotheses biased the yaw in fast turns; a narrow core and wide tails keep their shape),
    the groups from the same prior,
    moment matched (Choi et al. 2012);
  - else at the sampling time of the offline timing oracle;
  - else at the gateway stamp, which equals `sequential_ekf`.

  Each sample is used once: by its id from the oracle, else its online id from the delay model,
  else (motor) only the track that triggered the message.
  `time_offsets` (off by default): the offsets of the inclinometer and the two motors relative to
  the IMU are states, estimated from the consistency of the sensors (weakly observable: see the
  architecture doc 11.10).
- Time offset estimation outside the filter (`time_offset_estimation`, off by default,
  `TimeOffsetEstimator`): over a grid of offsets, the inclinometer's specific force against the
  IMU's (minus the inclinometer filter lag), and each track's speed change between two samples
  without slip against the integrated IMU forward acceleration and gyro yaw rate change; the
  posterior offsets shift and widen the delay PDFs of the inclinometer and the motors.
- Delay model (`delay_model`, a `DelayDistributionProvider`): it sees only the `TimingMetadata`
  of each message (kind, track, gateway stamp, sequence, whether its content is new), never the
  payload or an oracle, and returns a delay PDF and a sample id. Types: `none`; `gateway` (gateway
  stamps, online sample ids); `static` (one PDF per channel, made by `make_delay_pdf.py`;
  `mode: mean` uses the mean delay only, `shift` / `spread` distort it for mismatch studies);
  `hardware` (`HardwareTimingModel`, a `timing_file` made by `calibrate_timing_model.py` or from
  the hardware: per channel the sample age, device latency, bus wait, frame and gateway hold,
  convolved, plus the stamp rounding; with `lattice: true` it tracks the sampling lattice of each
  periodic channel from the stamps and, while the sample indices are unambiguous, conditions the
  PDF on the stamp's offset from the lattice; the absolute offset is not observable, its
  uncertainty is the channel's `offset_std`, the spread of the median transport over windows;
  `encoder_clock: true`: without a lattice lock, a motor's sample indices come from its encoder
  counts (count change over mean speed, rounded to whole periods; `counts_per_rev` and
  `velocity_window` of the timing file), so they stay unambiguous under heavy bus jitter;
  `export_features: true`: each prediction carries the online `TimingFeatures`, written by the
  replay's `--delay-report` as `f_*` columns, for `scn_estimator_learning`); `learned`
  (`LearnedDelayModel`: the hardware model plus a learned residual, a `model_file` made by
  `train_delay_model`: for a new sample, the mean of the hardware PDF plus a discrete distribution of
  the residual given the timing features (an ensemble, averaged), mixed with the hardware PDF, at least
  `min_hardware_weight` of it: wider PDFs where the training timing ends). Online sample ids: a sensor message with the same
  raw values as the previous one of its stream repeats that sample; a motor track has a new sample
  when its counts or speed differ from its previous message (the gateway may forward a sample before
  the message its TPDO triggers, and resend a stale one as fresh; such a message is then a
  measurement too), before its first TPDO only in a message the TPDO triggered.
- Track speed (`measurement_manager.motor_speed_source`): `counts` (default), the counts moved since
  the track's previous sample over whole TPDO periods (`motor_sample_period`; after silent TPDOs, one
  period; one missing while moving, two), or `rpm`, the driver's speed estimate. Recordings: the rpm
  is a ~100 ms mean updated on the driver's own cycle and held, so it lags the counts of the same TPDO
  by 0.07-0.15 s, per motor and power-up; unmodelled, every turn start looks like slip.
- Sensor filters in the measurement models, separate from the transport delay:
  `encoder_velocity_window` (the encoder speed is a count difference over the window: the speed
  half a window earlier, `v - a W/2`; 0.05 for the counts) and `filter_tau` of `specific_force` (inclinometer, also its
  angles) / `imu_specific_force` (first-order low pass: the state `tau` earlier under the process
  model). 0 = none (default).
- Initial yaw from gravity; the start point is the hull origin.
- Holds the encoder speeds while no TPDO arrives (zero-velocity update at standstill); paused
  when the motor current changes, which announces a speed change before the next TPDO.
- The navigation simulation defaults to periodic motor feedback even at standstill to avoid
  startup deadlocks. This is a modelling assumption, not a confirmed hardware property; see
  [Motor feedback at standstill](../simulation/README.md#motor-feedback-at-standstill). Repeated
  gateway reports need not represent new encoder samples.
- Publishes `nav_msgs/Odometry` with real covariance, and a `nav_msgs/Path`.

## Packages

| Package | Content |
|---|---|
| `scn_estimator_core` | Measurement manager, EKF, estimator pipeline, `GatewayObservationAdapter` (scn_msgs observations -> raw samples); ROS independent, unit tests |
| `scn_estimator_plugins` | BPE blocks `StateEstimatorBlock`, `EstimatorPathBlock`, `EstimatorTfBlock` (estimated odometry -> `tf2_msgs/TFMessage` for a `RosOutputBlock` on `/tf`), `MotorStatusWindowInputBlock` |
| `scn_estimator_msgs` | `MotorStatusWindow` (blackboard value of a motor input: `scn_msgs/CrawlerMotor` window), `SlipEstimate`, `EstimatorDiagnostics` |
| `scn_estimator_bringup` | `config/estimator.yaml` (blocks, topics, parameters), delay PDFs, timing and learned delay models |
| `scn_estimator_evaluation` | Evaluation against the simulator truth: `crawler_estimator_replay`, `evaluate_offline.py`, `config/evaluation.yaml`, `slip_evaluation.py`, `make_delay_pdf.py`, `calibrate_timing_model.py`; offline estimate of a rosbag: `crawler_estimator_bag`, `estimate_bag.py` |
| `scn_estimator_learning` | Offline learning of delay models: datasets from randomized simulated timing, their analysis, training of the learned residual (Python) |

## Build

This repository is the `src` folder of a colcon workspace. It needs BlockPluginEngine and
`scn_msgs` built and sourced first (the evaluation also `scn_sim_core` from `crawler_simulator`); the paths below assume
the three workspaces side by side and are run from the workspace root.

```bash
source /opt/ros/humble/setup.bash
source ../BlockPluginEngine/install/setup.bash
source ../crawler_simulator/install/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select scn_estimator_core && colcon test-result --verbose
```

## Usage

```bash
ros2 run block_plugin_engine block_plugin_engine --ros-args \
  -p config_file:=$(ros2 pkg prefix scn_estimator_bringup)/share/scn_estimator_bringup/config/estimator.yaml \
  -p autostart:=true -p use_sim_time:=true
```

| | Topics |
|---|---|
| In | `scn_msgs` observations, the same on the robot (`crawler_tcp_interface`) and in simulation: `/crawler/imu/gyro_raw`, `/crawler/imu/accel_raw`, `/crawler/motor1/raw`, `/crawler/motor2/raw`, `/crawler/inclinometer/angles_raw`, `/crawler/inclinometer/accel_raw` |
| Out | `/estimator/odom`, `/estimator/path`, `/estimator/diagnostics` (slip estimate, detector channels, measurement statistics, IMU accelerometer bias; timing: too old / repeated measurements, delay model predictions on the lattice / encoder clock, hypotheses per PDF, delay probability beyond the lag, time offsets, update time mean / max) |

Relative files of the state estimator block (delay PDFs, timing model) are found in its
`config_directory` (a path or `package://NAME/path`; `estimator.yaml`:
`package://scn_estimator_bringup/config`).

Parameters (sensor mounting, motor signs, noise, inclinometer source, ...) are in
`estimator.yaml` with comments.

The standard carries only the gateway time in whole milliseconds and no gateway sequence;
`GatewayObservationAdapter` numbers the samples in the order they are read and rebuilds the
combined motor status from the two motor topics (`motor1_side`, default `right`): the reported
track is fresh, the other repeats its last report; both tracks of one gateway frame (same time,
consecutive) make one status. Delay models calibrated or trained on the raw gateway sequence may
need regenerating with the scn_msgs replay.

## Offline estimate of a rosbag

`estimate_bag.py` runs the estimator on recorded scn_msgs observations (a bag of the robot's
receiver, or of `crawler_sim_node`) without ROS running, as fast as the bag can be read and
repeatable: `crawler_estimator_bag` passes the messages to the pipeline as the BPE block gets them
(record time as the arrival time, collected per block period, one update per period), on the
topics of the input blocks of the config. Per bag an estimate CSV (hull-plane state and std,
world pose, slip, contact context); for all bags a figure of the paths (hull plane, y up the slope,
2 sigma at the end).

```bash
ros2 run scn_estimator_evaluation estimate_bag.py rosbags/my_run --out my_run_estimate
ros2 run scn_estimator_evaluation estimate_bag.py run1 run2 run3 --out runs          # one figure
ros2 run scn_estimator_evaluation estimate_bag.py run1 --config variant.yaml --override "{context: {mass: 18.0}}"
crawler_estimator_bag --config estimator.yaml --bag run1 --out run1.csv
```

`estimator.yaml` holds the simulator's motor and sensor filters. A bag of the robot needs the robot's values
(as in crawler_ws `config/estimator_tcp_interface.yaml`):

```bash
ros2 run scn_estimator_evaluation estimate_bag.py rosbags/my_run --out my_run_estimate \
  --override "{context: {force_per_current: 11.5}, specific_force: {filter_tau: 0.0}}"
```

A bag whose metadata the installed rosbag2 cannot read (recorded with a newer ROS 2) is read from
its storage file directly. Messages recorded with other scn_msgs definitions (before the
scn_msgs refactor) do not decode; they are counted per topic.

## Offline evaluation

`evaluate_offline.py` simulates every case of `scn_estimator_evaluation/config/evaluation.yaml`
with `crawler_sim_cli` for each seed, replays the observable CSV files through the same estimator
pipeline as the BPE block (`crawler_estimator_replay`, no ROS, truth not read unless the slip
oracle is on). The replay first turns the CSV into the scn_msgs observations the estimator
gets on the robot (as `crawler_sim_node` publishes them); the CSV's gateway sequence only joins
them with the truth. `--gateway-raw` replays the raw gateway output instead (the former behaviour).
The estimator files are found in `estimator_config_dir` of `evaluation.yaml`
(`package://scn_estimator_bringup/config`). It compares
the estimate with the simulator's ground truth on a fixed time grid: position / yaw / speed /
yaw-rate errors (overall, in and outside slip intervals), NEES statistics, and the slip of the run.
The latest estimate before a grid time is predicted to it with the process model
(`metrics.estimate_hold: propagate`; `hold` compares it as is, which favours estimates that lead).
`estimator.yaml` is the simulator's configuration and is evaluated as it is (`estimator_override: none`).
An `estimator_overrides` entry of `evaluation.yaml` can be merged into it with `--estimator-override NAME`,
e.g. `robot_sensor_filters` (the robot's motor and sensor filters).

```bash
ros2 run scn_estimator_evaluation evaluate_offline.py                      # all cases and seeds
ros2 run scn_estimator_evaluation evaluate_offline.py --cases C,D --seeds 1
ros2 run scn_estimator_evaluation evaluate_offline.py --estimator-config variant.yaml --out eval_variant
ros2 run scn_estimator_evaluation evaluate_offline.py --slip-estimator off,config,labels,velocity
ros2 run scn_estimator_evaluation evaluate_offline.py --slip-estimator off,filter --timing gateway,known
```

`--slip-estimator` chooses the slip estimator of the filter: `config` (the detector of
`estimator.yaml`), `off` (no slip handling), or an oracle (offline only): `labels` (which tracks
slip, their slip velocity unknown), `velocity` (the true slip velocities). Several are run one
after the other and compared (`comparison.csv`). Slip metrics (`slip_evaluation.py`): detection
precision / recall / F1 per track and for both, recall of severe slip, false alarm rate, entry
and exit delay; slip velocity RMSE, negative log-likelihood and 1/2/3-sigma coverage; ground
speed RMSE without / with the slip correction.

`--timing` chooses how measurement times are handled, from `timings` of `evaluation.yaml`:
`gateway` (sequential EKF at the gateway stamps), `ids` (fixed lag at the gateway stamps, each
sample once), `mean` / `pdf` (the mean delay / the delay PDF of the case: `delay_pdf`), `known`
(the true sampling times from `truth_timing.csv`, an oracle; the velocity / labels slip oracles
then also use the sampling times), and mismatched PDFs (`pdf_default`, `pdf_shift`, `pdf_narrow`,
`pdf_wide`). These take the sample ids from `truth_timing.csv` (`known` also the times);
`ids_online` / `pdf_online` use the online sample ids instead, as do `hardware_base` (the
hardware timing model without the lattice), `hardware` (with it) and `learned` (with the learned
residual of `config/learned_delay/sim_random.yaml`, trained on randomized timing); their timing files are the
case's `timing_model` (`config/timing_model`: `sim_default` / `sim_stress` calibrated from
`crawler_simulator/data`, `zero` for the ideal timing). Case M has a timing no file was
calibrated on (unseen: the CAN defaults).
`known_slip` / `learned_slip` also run the slip filter at the true sampling times
(`slip_filter.time_source: oracle`); `learned_ids` is the control of `learned_slip` (the oracle's
sample ids in the fixed lag, the slip filter on gateway stamps).

`--export-config FILE` with one `--timing` only writes the estimator yaml of that variant
(`estimator.yaml` with the estimator override and the timing changes) for the live estimator;
`run_all.sh --timing NAME` of the workspace starts the estimator with it (without `--timing`: `estimator.yaml`,
which is the `learned` variant). Variants with an oracle cannot run live.

Every replay also writes `delay_report.csv` (`--delay-report`): per measurement the true delay
and whether it is a new sample, with the delay model's PDF and online identity. From it:
`delay_crps_ms` (CRPS of the true delay under the PDF, also per sensor group), `delay_mae_ms`,
`delay_cov50` / `delay_cov90` / `delay_cov95` (true delay in the central intervals), `delay_nll`
(log score at 1 ms), `delay_pit_ks` (KS distance of the PIT from uniform: calibration),
`delay_explained` (delay variance explained by the per-message mean; 0 for a fixed PDF),
`delay_hypotheses`, `id_missed` / `id_false_new` (new samples taken as repeats / repeats taken
as new, %). They compare delay models without the filter. The replay log also gives the update
time (mean / max per pipeline update).
Cases S and T stress the timing (slower, busier bus; longer device latencies).

Delay PDFs (`config/delay_pdf`) are made from a simulator run:
`make_delay_pdf.py SIM_OUT/truth_timing.csv --out pdf.yaml` (delay of the first arrival of each
sample, 1 ms bins; sensor filters are in the measurement models, not in the PDF).
`sim_default.yaml` / `sim_stress.yaml` (and the timing models of the same names) come from
`crawler_simulator/data/sim_default_v2` / `sim_stress_v2` (CAN timing / the timing of S and T; default motion,
seed 42, 100 s, the simulator after the encoder speed and contact calibration of 2026-10-25); `zero.yaml` is the
ideal timing.

Cases, seeds, output directory (`output_dir`, default `eval_out` in the current directory),
plots and metric settings are in `evaluation.yaml`; `--help` lists the options. Output:
`summary.csv` (mean / std / median / min / max over seeds), `runs.csv`, and per run the
simulator output, `estimate.csv` and `plots.png`. A single replay:
`crawler_estimator_replay --config estimator.yaml --data SIM_OUT --out estimate.csv`
(`--backend fixed_lag --timing-oracle` for the known timing; `--sample-ids` gives only the
sample ids; `--override '{delay_model: {pdf_file: pdf.yaml}}'` is merged into the config, may be
repeated; `--gateway-raw` for the raw gateway output).
