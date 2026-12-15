<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# scn_estimator_learning

Offline learning of delay models (M8): datasets from simulated runs with randomized timing, their analysis,
and later the training of a learned residual on top of the hardware timing model. Python, offline only;
the features are computed online in C++ (`TimingFeatures` of `scn_estimator_core`), so a trained model
uses the same features on the robot.

## Colcon disable

> ATTENTION:
> This component is disable in the automatic compilation in colcon build due to issues on
> its dependencies and because it is not a running component but a training tool.
> While the COLCON_IGNORE file exists in its directory the colcon build process will skip it.

## Authorship and license

**Author:** Guanliang Li.

The software is distributed under the BSD 3-Clause License (see [LICENSE](LICENSE)).

Physics randomization (Phase H): `config/physics.yaml` samples dimensionless groups (traction margin
mu_k N / (m g), sideways friction ratio, gear efficiency, contact length / separation, mass, low-friction
patches by their own margin) and maps them to simulator parameters (`randomize.physics_overlay`, also returning
the sampled context); it draws again until the robot can hold on the plate (also sideways) and turn in place.

```bash
ros2 run scn_estimator_learning physics_ratios --samples 100       # do the ranges contain the recordings?
ros2 run scn_estimator_learning make_physics_cases --cases 30 --out physics_cases.yaml
ros2 run scn_estimator_evaluation evaluate_offline.py --config physics_cases.yaml --slip-estimator filter,labels
```

`physics_ratios`: per sample the motion of the recordings (climb and descend at 0.1 m/s, turn in place at +-0.245
m/s) and the ratios measured there: the turn ratio (mainly the sideways friction ratio), |current| turning /
climbing (mainly sideways ratio * traction margin) and descending / climbing (mainly the gear efficiency);
`summary.md` places the recorded point among the samples (nearest sample, convex hull). `make_physics_cases`: the
repository's evaluation.yaml with random physics cases (random motion, CAN timing) and their context in
`physics_context.csv`.

```bash
ros2 run scn_estimator_learning export_dataset                   # config/dataset.yaml
ros2 run scn_estimator_learning export_dataset --configs 4 --runs-per-config 1 --out delay_dataset_small
ros2 run scn_estimator_learning analyze_dataset delay_dataset    # correlations, plots, a baseline learner
ros2 run scn_estimator_learning train_delay_model delay_dataset  # config/training.yaml -> delay_dataset/model
```

`export_dataset`: per random timing configuration a calibration run (its timing file) and runs replayed
through the hardware timing model with `export_features: true`; one row per new sample with the `f_*`
features (online only) and the label `residual` = true delay - mean of the hardware model's PDF. Splits are
by configuration. With a probability a run uses another configuration's timing file (calibration error).
The background load is capped (`max_background_load`); a share of the configurations comes from the high-load
regime (`high_load`), where the dynamic residual is largest, some with all background frames above the devices
in priority (`high_priority`). Each row carries `bus_load`, the background share of the bus.

Rows are the messages the filter applies (new by the online sample identity), not the truth's first arrivals.

`analyze_dataset`: per sensor group and target (`residual`; `dynamic` = residual minus its median over the run
and channel), for all applied rows and for those with a correct identity (identity errors: applied as new but
a late repeat of an earlier sample), the residual left by the hardware model, the rank correlation and mutual
information of every feature with it, binned residual against the strongest features, and a gradient-boosting
regressor trained on the train configurations and scored on the test configurations: skill = 1 - MSE / MSE of
predicting zero (the hardware model alone), also without the features of the configuration or without the
long windows, and by timing file (own / other) and background load (low < 0.1 <= mid < 0.3 <= high).

`train_delay_model`: per sensor group an ensemble of MLPs (PyTorch, CPU; `ensemble` members, each on a bootstrap
of the train configurations, averaged: the members disagree away from the training timing) from the timing features, without those of the
configuration (`exclude`), to a softmax over residual bins; target: the dynamic residual (the level is left to
the time offset estimation). Trained on the train configurations, stopped on the validation ones; the weight of
the hardware PDF in the mixture is fitted on the validation runs with their own timing file. `report.md` scores
the test configurations against the hardware PDF, the residual histogram and gradient boosting: log score, CRPS,
50 / 90 / 95 % coverage, PIT and std, by timing file, load and encoder side. `delay_model.yaml` is the
`model_file` of `delay_model.type: learned` (inference in C++, `LearnedDelayModel`, no libtorch).
