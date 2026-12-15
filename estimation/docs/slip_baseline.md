<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# Slip baseline (frozen)

Date: 2026-10-22. The slip estimation parameters are frozen from here on; later changes are compared with this record.

## Versions

| Repository | Commit |
|---|---|
| crawler_estimator | 99770bc + default `slip_estimator: filter` |
| crawler_simulator | 41ea652 |
| blockpluginengine | 9996839 |

```bash
ros2 run crawler_estimator_evaluation evaluate_offline.py \
  --cases C,D,E,F,G,H,I,K --seeds 1,2,3 \
  --slip-estimator off,detector,filter,velocity --out eval_slip_baseline
```

These numbers hold each estimate unchanged until the next one (`metrics.estimate_hold: hold`) and do not model the sensor filters (`--estimator-override none`), the evaluator's behaviour at the time; the defaults are now `propagate` and `simulator_sensor_filters`, which give other values.

Cases (`crawler_estimator_evaluation/config/evaluation.yaml`): C/D one-sided slip while turning, E/F no slip, G one-sided slip driving straight, H/K both tracks spinning, I sliding while parked. C/E ideal timing, the others CAN timing. Values are means over the 3 seeds.

## Results

### Position RMSE [m]

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 0.196 | 0.021 | 0.009 | 0.005 |
| D | 0.153 | 0.012 | 0.006 | 0.004 |
| E | 0.006 | 0.006 | 0.009 | 0.006 |
| F | 0.005 | 0.005 | 0.007 | 0.005 |
| G | 0.160 | 0.093 | 0.110 | 0.046 |
| H | 0.297 | 0.203 | 0.104 | 0.008 |
| I | 0.674 | 0.075 | 0.050 | 0.028 |
| K | 0.673 | 0.472 | 0.222 | 0.018 |

### Speed RMSE [m/s]

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 0.221 | 0.058 | 0.015 | 0.011 |
| D | 0.224 | 0.044 | 0.012 | 0.011 |
| E | 0.014 | 0.014 | 0.017 | 0.014 |
| F | 0.013 | 0.013 | 0.015 | 0.013 |
| G | 0.060 | 0.031 | 0.038 | 0.016 |
| H | 0.128 | 0.095 | 0.040 | 0.028 |
| I | 0.316 | 0.086 | 0.077 | 0.069 |
| K | 0.220 | 0.140 | 0.073 | 0.043 |

### Pose NEES mean

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 567.4 | 10.6 | 3.7 | 3.5 |
| D | 1056.5 | 8.2 | 5.9 | 4.0 |
| E | 2.9 | 2.9 | 3.3 | 2.9 |
| F | 4.6 | 4.6 | 4.6 | 4.6 |
| G | 1809.2 | 701.4 | 632.1 | 607.4 |
| H | 5467.8 | 177.5 | 43.4 | 4.0 |
| I | 22376.7 | 77.5 | 13.6 | 2.9 |
| K | 24573.6 | 84.0 | 74.5 | 4.3 |

### Slip detection F1

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | - | 0.87 | 0.93 | 0.98 |
| D | - | 0.88 | 0.94 | 0.98 |
| E | - | - | - | - |
| F | - | - | - | - |
| G | - | 0.54 | 0.46 | 0.94 |
| H | - | 0.44 | 0.49 | 0.97 |
| I | - | 0.85 | 0.91 | 0.99 |
| K | - | 0.62 | 0.68 | 0.97 |

### False alarm rate

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 0.000 | 0.018 | 0.001 | 0.000 |
| D | 0.000 | 0.021 | 0.000 | 0.000 |
| E | 0.000 | 0.000 | 0.000 | 0.000 |
| F | 0.000 | 0.000 | 0.000 | 0.000 |
| G | 0.000 | 0.009 | 0.000 | 0.000 |
| H | 0.000 | 0.029 | 0.002 | 0.000 |
| I | 0.000 | 0.000 | 0.000 | 0.000 |
| K | 0.000 | 0.067 | 0.010 | 0.000 |

### Slip velocity RMSE [m/s]

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 0.052 | 0.052 | 0.018 | 0.012 |
| D | 0.052 | 0.051 | 0.016 | 0.010 |
| E | 0.000 | 0.000 | 0.003 | 0.000 |
| F | 0.000 | 0.000 | 0.001 | 0.000 |
| G | 0.065 | 0.065 | 0.039 | 0.014 |
| H | 0.131 | 0.092 | 0.053 | 0.031 |
| I | 0.332 | 0.106 | 0.108 | 0.078 |
| K | 0.226 | 0.134 | 0.100 | 0.051 |

### Slip velocity NLL

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 10.06 | -1.21 | -2.91 | -3.19 |
| D | 10.03 | -1.81 | -3.05 | -3.30 |
| E | -3.69 | -3.69 | -3.39 | -3.68 |
| F | -3.69 | -3.69 | -3.43 | -3.68 |
| G | 17.71 | 0.27 | -1.63 | -3.10 |
| H | 82.32 | 29.43 | -0.88 | -2.46 |
| I | 548.13 | 12.09 | -2.04 | -3.38 |
| K | 251.06 | 62.43 | 1.21 | -1.16 |

### Slip velocity 2-sigma coverage

| Case | off | detector | filter | velocity |
|---|---:|---:|---:|---:|
| C | 0.869 | 0.982 | 0.981 | 0.990 |
| D | 0.868 | 0.985 | 0.983 | 0.989 |
| E | 1.000 | 1.000 | 1.000 | 1.000 |
| F | 1.000 | 1.000 | 1.000 | 1.000 |
| G | 0.902 | 0.944 | 0.917 | 0.985 |
| H | 0.891 | 0.895 | 0.925 | 0.992 |
| I | 0.953 | 0.957 | 0.954 | 0.994 |
| K | 0.810 | 0.886 | 0.890 | 0.982 |
## Conclusions

- Default slip estimator: `filter`. Better than `detector` in C/D/H/I/K; about 2 mm worse without slip (E/F), slightly worse in G.
- `detector` stays as a comparison baseline.
- The gap to the `velocity` oracle is mainly common slip (H/K), which the onboard sensors observe poorly.

## Known limitations

- A gentle onset of common slip (e.g. stopping within 0.2 s) is not detected by `filter` (`GentleCommonSlipIsNotSeen` in `test_slip_filter`).
- Sideways slip is not modelled: G keeps about 4.5 cm RMSE even with the `velocity` oracle.
- Timing is not visible in these metrics: CAN timing (D/F) is no worse than ideal timing (C/E). The known-delay fixed-lag estimator is the basis for the delay-aware stages, not a fix for an error seen here.
