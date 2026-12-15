#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Offline evaluation: simulate every case and seed, replay through the estimator, compare with the truth.

  ros2 run crawler_estimator_evaluation evaluate_offline.py
  ros2 run crawler_estimator_evaluation evaluate_offline.py --cases C,D --seeds 1 --out eval_cd
  ros2 run crawler_estimator_evaluation evaluate_offline.py --slip-estimator off,detector,filter,labels,velocity
  ros2 run crawler_estimator_evaluation evaluate_offline.py --slip-estimator off,filter --timing gateway,known
  ros2 run crawler_estimator_evaluation evaluate_offline.py --slip-estimator filter --timing gateway,mean,pdf,known
  ros2 run crawler_estimator_evaluation evaluate_offline.py --estimator-override none   # without the sim's sensor filters
  ros2 run crawler_estimator_evaluation evaluate_offline.py --timing learned --export-config live.yaml   # for run_all.sh

Output:
  <out>/summary.csv, runs.csv, comparison.csv (several variants)
  <out>/<case>/seed<N>/sim/, estimate.csv, plots.png

Slip estimators: config (of the estimator yaml) | off | detector | filter | labels, velocity (oracles).
Timing: the `timings` of the evaluation config, e.g. gateway (sequential EKF at the gateway stamps), known (fixed lag
at the true sampling times, oracle), mean / pdf (fixed lag with the mean delay / the delay PDF).

Metrics (fixed time grid):
  pos_*        position error [m]; gain_slip / gain_noslip: growth in / outside slip
  yaw_*        yaw error [deg]
  v_rmse       forward speed error [m/s]
  r_rmse       yaw rate error [deg/s]
  nees_*       NEES of the pose (3 dof) and yaw (1 dof)
  slip_time, slip_l, slip_r, lateral   truth slip of the run
  slip_*, slipv_*, ground_*            slip estimation (slip_evaluation.py)
  delay_*      delay PDF of the delay model at each new sample: CRPS [ms] (all, enc / imu / incl), mean error
               [ms], coverage of the 25-75 / 5-95 / 2.5-97.5 % intervals, log score at 1 ms (nll), KS distance of
               the PIT from uniform (calibration), variance explained by the per-message mean, hypotheses
  id_*         online sample identity: new samples taken as repeats, repeats taken as new [%]
"""

import argparse
import concurrent.futures
import csv
import math
import os
import subprocess
import sys

import numpy as np
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import slip_evaluation  # noqa: E402  (installed next to this script)

METRICS = [
    "pos_rmse", "pos_rmse_slip", "pos_rmse_noslip", "pos_max", "pos_final", "pos_gain_slip", "pos_gain_noslip",
    "yaw_rmse", "yaw_rmse_slip", "yaw_rmse_noslip", "yaw_final",
    "v_rmse", "r_rmse",
    "nees_pose_mean", "nees_pose_median", "nees_pose_p95", "nees_pose_in95",
    "nees_yaw_mean", "nees_yaw_median", "nees_yaw_in95",
    "slip_time", "slip_l", "slip_r", "lateral",
] + slip_evaluation.METRICS + [
    "delay_crps_ms", "delay_crps_enc_ms", "delay_crps_imu_ms", "delay_crps_incl_ms", "delay_mae_ms", "delay_cov90",
    "delay_cov50", "delay_cov95", "delay_nll", "delay_pit_ks", "delay_explained", "delay_hypotheses",
    "id_missed", "id_false_new",
]
TABLES = [
    ("position [m]", ["pos_rmse", "pos_rmse_noslip", "pos_rmse_slip", "pos_max", "pos_final",
                      "pos_gain_slip", "pos_gain_noslip"]),
    ("yaw [deg], speed [m/s], yaw rate [deg/s]",
     ["yaw_rmse", "yaw_rmse_noslip", "yaw_rmse_slip", "yaw_final", "v_rmse", "r_rmse"]),
    ("consistency (consistent: NEES pose mean 3, yaw mean 1, in95 0.95)",
     ["nees_pose_mean", "nees_pose_median", "nees_pose_p95", "nees_pose_in95",
      "nees_yaw_mean", "nees_yaw_median", "nees_yaw_in95"]),
    ("slip in the runs (truth)", ["slip_time", "slip_l", "slip_r", "lateral"]),
] + slip_evaluation.TABLES + [
    ("delay PDF (CRPS, mean error [ms]) and online sample identity [%]",
     ["delay_crps_ms", "delay_crps_enc_ms", "delay_crps_imu_ms", "delay_crps_incl_ms", "delay_mae_ms", "delay_cov90",
      "delay_cov50", "delay_cov95", "delay_nll", "delay_pit_ks", "delay_explained", "delay_hypotheses",
      "id_missed", "id_false_new"]),
]
# Metrics of the comparison table.
COMPARISON = ["pos_rmse", "pos_final", "v_rmse", "yaw_rmse", "nees_pose_mean", "slip_f1", "slip_recall_severe",
              "slip_false_rate", "slip_entry_delay", "slip_exit_delay", "slipv_rmse", "slipv_nll", "slipv_cov2",
              "ground_rmse", "delay_crps_ms", "delay_crps_enc_ms", "delay_crps_imu_ms", "delay_crps_incl_ms",
              "delay_mae_ms", "delay_cov90", "id_missed", "id_false_new"]
DELAY_GROUPS = {"enc": ("motor_encoder_l", "motor_encoder_r"), "imu": ("gyro", "accel"),
                "incl": ("inclinometer", "inclinometer_accel")}
CHI2_95 = {1: 3.841459, 3: 7.814728}
SLIP_LABELS = ["label_slip_l", "label_slip_r", "label_lateral_slip", "label_sliding"]
DEFAULT_METRICS = {"grid_rate": 100.0, "slip_margin": 0.15, "nees_start": 0.5, "estimate_hold": "propagate",
                   **slip_evaluation.DEFAULTS}
SLIP_ESTIMATORS = ["config", "off", "detector", "filter", "labels", "velocity"]


def resolve_config_dir(config, config_path):
    """Directory of the estimator files of an evaluation config: estimator_config_dir (relative to the config, or
    package://NAME/path), else the config's own directory."""
    base = os.path.dirname(os.path.abspath(config_path))
    directory = config.get("estimator_config_dir", ".")
    scheme = "package://"
    if directory.startswith(scheme):
        package, _, rest = directory[len(scheme):].partition("/")
        return os.path.join(get_package_share_directory(package), rest)
    return os.path.join(base, directory)


def package_prefix(package):
    """Install prefix of a package (also plain CMake ones)."""
    try:
        return get_package_prefix(package)
    except PackageNotFoundError:
        for prefix in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep):
            if prefix and os.path.basename(os.path.normpath(prefix)) == package:
                return prefix
    sys.exit(f"package {package} not found: build the workspace and source install/setup.bash")


def read_columns(path):
    with open(path) as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise RuntimeError(f"{path} is empty")
    columns = {}
    for key in rows[0]:
        try:
            columns[key] = np.array([float(row[key]) for row in rows])
        except ValueError:
            pass  # text columns (e.g. slip_source) are not needed for the metrics
    return columns


def wrap(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def rms(values):
    return float(np.sqrt(np.mean(values ** 2))) if values.size else float("nan")


def on_grid(truth, est, settings):
    """Truth and estimate on the common fixed-rate time grid, plus the slip mask."""
    # Last update per stamp.
    _, last = np.unique(est["t"][::-1], return_index=True)
    keep = np.sort(len(est["t"]) - 1 - last)
    est = {key: values[keep] for key, values in est.items()}

    start = max(est["t"][0], truth["t"][0])
    end = min(est["t"][-1], truth["t"][-1])
    t = np.arange(start, end + 1e-9, 1.0 / settings["grid_rate"])
    held = np.searchsorted(est["t"], t, side="right") - 1  # latest estimate at each grid time
    e = {key: values[held] for key, values in est.items()}
    if settings["estimate_hold"] == "propagate":
        # Predicted to the grid time like the filter (constant acceleration and yaw rate); covariance held.
        dt = t - e["t"]
        e["x"] = e["x"] + e["v"] * np.cos(e["yaw"]) * dt
        e["y"] = e["y"] + e["v"] * np.sin(e["yaw"]) * dt
        e["yaw"] = wrap(e["yaw"] + e["r"] * dt)
        e["v"] = e["v"] + e["a"] * dt
    elif settings["estimate_hold"] != "hold":
        raise ValueError("metrics.estimate_hold must be propagate or hold")
    g = {"t": t}
    for key in ("x", "y", "u", "r"):
        g[key] = np.interp(t, truth["t"], truth[key])
    g.update(slip_evaluation.truth_on_grid(truth, t))
    g["psi"] = np.interp(t, truth["t"], np.unwrap(truth["psi"]))

    # Slip intervals, widened by the margin.
    slipping = np.zeros(truth["t"].size, dtype=bool)
    for label in SLIP_LABELS:
        slipping |= truth[label] > 0.5
    slip_times = truth["t"][slipping]
    if slip_times.size:
        i = np.searchsorted(slip_times, t)
        before = slip_times[np.clip(i - 1, 0, slip_times.size - 1)]
        after = slip_times[np.clip(i, 0, slip_times.size - 1)]
        g["slip"] = np.minimum(np.abs(t - before), np.abs(after - t)) <= settings["slip_margin"]
    else:
        g["slip"] = np.zeros(t.size, dtype=bool)
    return g, e


def evaluate(truth_path, estimate_path, settings):
    truth = slip_evaluation.nominal_slip(read_columns(truth_path), settings)
    g, e = on_grid(truth, read_columns(estimate_path), settings)
    t, slip = g["t"], g["slip"]

    dx, dy = e["x"] - g["x"], e["y"] - g["y"]
    dyaw = wrap(e["yaw"] - g["psi"])
    pos = np.hypot(dx, dy)
    yaw_deg = np.degrees(dyaw)

    # Position error growth during slip.
    edges = np.diff(np.concatenate(([0], slip.astype(int), [0])))
    gain_slip = sum(pos[min(end, pos.size - 1)] - pos[begin]
                    for begin, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)))

    late = t >= t[0] + settings["nees_start"]
    nees_pose = []
    for i in np.flatnonzero(late):
        cov = np.array([
            [e["std_x"][i] ** 2, e["cov_x_y"][i], e["cov_x_yaw"][i]],
            [e["cov_x_y"][i], e["std_y"][i] ** 2, e["cov_y_yaw"][i]],
            [e["cov_x_yaw"][i], e["cov_y_yaw"][i], e["std_yaw"][i] ** 2],
        ])
        error = np.array([dx[i], dy[i], dyaw[i]])
        try:
            nees_pose.append(float(error @ np.linalg.solve(cov, error)))
        except np.linalg.LinAlgError:
            pass
    nees_pose = np.array(nees_pose)
    nees_yaw = (dyaw[late] / e["std_yaw"][late]) ** 2

    def stat(values, function):
        return float(function(values)) if values.size else float("nan")

    dt = np.diff(truth["t"], prepend=truth["t"][0])
    return {
        "pos_rmse": rms(pos),
        "pos_rmse_slip": rms(pos[slip]),
        "pos_rmse_noslip": rms(pos[~slip]),
        "pos_max": float(np.max(pos)),
        "pos_final": float(pos[-1]),
        "pos_gain_slip": float(gain_slip),
        "pos_gain_noslip": float(pos[-1] - pos[0] - gain_slip),
        "yaw_rmse": rms(yaw_deg),
        "yaw_rmse_slip": rms(yaw_deg[slip]),
        "yaw_rmse_noslip": rms(yaw_deg[~slip]),
        "yaw_final": abs(float(yaw_deg[-1])),
        "v_rmse": rms(e["v"] - g["u"]),
        "r_rmse": math.degrees(rms(e["r"] - g["r"])),
        "nees_pose_mean": stat(nees_pose, np.mean),
        "nees_pose_median": stat(nees_pose, np.median),
        "nees_pose_p95": stat(nees_pose, lambda v: np.percentile(v, 95)),
        "nees_pose_in95": stat(nees_pose, lambda v: np.mean(v <= CHI2_95[3])),
        "nees_yaw_mean": stat(nees_yaw, np.mean),
        "nees_yaw_median": stat(nees_yaw, np.median),
        "nees_yaw_in95": stat(nees_yaw, lambda v: np.mean(v <= CHI2_95[1])),
        "slip_time": float(np.mean(slip)),
        "slip_l": float(np.sum(np.abs(truth["slip_velocity_l"]) * dt)),
        "slip_r": float(np.sum(np.abs(truth["slip_velocity_r"]) * dt)),
        "lateral": float(np.sum(np.abs(truth["v"]) * dt)),
        **slip_evaluation.slip_metrics(t, g, e, settings),
    }


def plot_run(truth_path, estimate_path, settings, title, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    truth = slip_evaluation.nominal_slip(read_columns(truth_path), settings)
    g, e = on_grid(truth, read_columns(estimate_path), settings)
    t = g["t"]
    pos = np.hypot(e["x"] - g["x"], e["y"] - g["y"])
    pos_3sigma = 3.0 * np.sqrt(e["std_x"] ** 2 + e["std_y"] ** 2)
    yaw = np.degrees(wrap(e["yaw"] - g["psi"]))
    yaw_3sigma = 3.0 * np.degrees(e["std_yaw"])

    figure, axes = plt.subplots(2, 2, figsize=(12, 8))
    figure.suptitle(title)

    def shade_slip(axis):
        edges = np.diff(np.concatenate(([0], g["slip"].astype(int), [0])))
        for begin, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
            axis.axvspan(t[begin], t[end - 1], color="tab:red", alpha=0.12, lw=0)

    ax = axes[0, 0]
    ax.plot(truth["x"], truth["y"], label="truth")
    ax.plot(e["x"], e["y"], "--", label="estimate")
    ax.set_xlabel("hull x [m]")
    ax.set_ylabel("hull y [m]")
    ax.set_title("trajectory")
    ax.axis("equal")
    ax.legend()

    ax = axes[0, 1]
    ax.plot(t, pos, label="|position error|")
    ax.plot(t, pos_3sigma, "--", label="3 sigma")
    shade_slip(ax)
    ax.set_ylabel("[m]")
    ax.set_title("position error (red: slip)")
    ax.legend()

    ax = axes[1, 0]
    ax.plot(t, yaw, label="yaw error")
    ax.plot(t, yaw_3sigma, "--", color="tab:orange", label="+-3 sigma")
    ax.plot(t, -yaw_3sigma, "--", color="tab:orange")
    shade_slip(ax)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("[deg]")
    ax.set_title("yaw error")
    ax.legend()

    ax = axes[1, 1]
    line_l, = ax.plot(truth["t"], truth["slip_velocity_l"], label="left")
    line_r, = ax.plot(truth["t"], truth["slip_velocity_r"], label="right")
    shade_slip(ax)
    title = "track slip velocity (solid: truth"
    if "slip_v_l" in e:
        ax.plot(t, e["slip_v_l"], "--", color=line_l.get_color(), lw=1)
        ax.plot(t, e["slip_v_r"], "--", color=line_r.get_color(), lw=1)
        title += ", dashed: estimate"
    title += ")"
    if "slip_l" in e:
        # Flagged slip as ticks.
        low = min(np.min(truth["slip_velocity_l"]), np.min(truth["slip_velocity_r"]), 0.0)
        span = max(np.ptp(np.concatenate((truth["slip_velocity_l"], truth["slip_velocity_r"]))), 0.01)
        for flag, line, row in ((e["slip_l"], line_l, 1), (e["slip_r"], line_r, 2)):
            marked = flag > 0.5
            ax.plot(t[marked], np.full(marked.sum(), low - 0.05 * row * span), "|", color=line.get_color(), ms=4)
        title += ", ticks: flagged"
    ax.set_xlabel("t [s]")
    ax.set_ylabel("[m/s]")
    ax.set_title(title)
    ax.legend()

    figure.tight_layout()
    figure.savefig(path, dpi=90)
    plt.close(figure)


def run(command, log_path):
    with open(log_path, "w") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed, see {log_path}")


def timing_changes(spec, case, options):
    """Backend, oracle and estimator block changes of a timing variant (`timings` of the evaluation config)."""
    # Without a delay model the slip filter has no sampling times of the model: gateway stamps, unless the
    # variant sets its time_source (e.g. the oracle's).
    gateway_slip = {"slip_filter": {"time_source": "gateway"}}
    # Estimator changes of the case itself (e.g. its privileged context), after those of the variant.
    case_changes = [case["estimator"]] if case.get("estimator") else []
    if not spec:
        # The naive baseline, whatever estimator.yaml defaults to: sequential EKF at the gateway stamps.
        return "sequential_ekf", "none", [{"delay_model": {"type": "none"}}, gateway_slip] + case_changes
    oracle = spec.get("oracle", "none")
    if oracle not in ("none", "ids", "times"):
        raise ValueError(f"timing oracle must be none, ids or times, not {oracle}")
    changes = []
    model = dict(spec.get("delay_model", {}))
    # Files of the case or given: static PDFs, or a hardware timing model.
    for key, kind, file_key in (("delay_pdf", "static", "pdf_file"), ("timing_model", "hardware", "timing_file"),
                                ("learned_model", "learned", "model_file")):
        if spec.get(key):
            path = case.get(key, options["default_" + key]) if spec[key] == "case" else spec[key]
            model.update({"type": kind, file_key: os.path.join(options["config_dir"], path)})
    # A variant without a delay model of its own has none, whatever estimator.yaml defaults to.
    model.setdefault("type", "none")
    changes.append({"delay_model": model})
    if model["type"] == "none":
        changes.append(gateway_slip)
    if spec.get("estimator"):
        changes.append(spec["estimator"])
    return "fixed_lag", oracle, changes + case_changes


def timing_arguments(spec, case, options):
    """Replay arguments of a timing variant."""
    backend, oracle, changes = timing_changes(spec, case, options)
    arguments = ["--backend", backend] if backend else []
    arguments += {"none": [], "ids": ["--sample-ids"], "times": ["--timing-oracle"]}[oracle]
    for change in changes:
        arguments += ["--override", yaml.safe_dump(change, default_flow_style=True).strip()]
    return arguments


def merge(base, changes):
    """Merges the map `changes` into `base` (recursively, in place), as the replay's --override."""
    for key, value in changes.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value


def export_config(path, timing, options):
    """Writes the estimator yaml of one timing variant (for the live estimator, e.g. run_all.sh)."""
    backend, oracle, changes = timing_changes(options["timing_spec"], {}, options)
    if oracle != "none":
        sys.exit(f"timing {timing} needs the offline oracle ({oracle}); it cannot run live")
    with open(options["estimator_config"]) as file:
        config = yaml.safe_load(file)
    blocks = [b for b in config["blocks"] if b.get("name") == options["estimator_block"]]
    if len(blocks) != 1:
        sys.exit(f"{options['estimator_config']}: no block {options['estimator_block']}")
    block = blocks[0].setdefault("config", {})
    for change in ([options["estimator_override"]] if options["estimator_override"] else []) + changes:
        merge(block, change)
    if backend:
        block["estimator_backend"] = backend
    with open(path, "w") as file:
        file.write(f"# Generated by evaluate_offline.py --export-config (timing {timing}) from "
                   f"{options['estimator_config']}\n")
        yaml.safe_dump(config, file, sort_keys=False, width=120)
    print(f"timing {timing} -> {path}")


def delay_metrics(path):
    """Delay PDF and sample identity metrics from a replay --delay-report."""
    with open(path) as file:
        rows = list(csv.DictReader(file))
    nan = float("nan")
    scored = [r for r in rows if r["new_sample"] == "1" and r["pdf_crps"]]
    metrics = {"delay_crps_ms": nan, "delay_mae_ms": nan, "delay_cov90": nan}
    if scored:
        delay = np.array([float(r["true_delay"]) for r in scored])
        metrics["delay_crps_ms"] = 1e3 * float(np.mean([float(r["pdf_crps"]) for r in scored]))
        metrics["delay_mae_ms"] = 1e3 * float(np.mean(np.abs(np.array([float(r["pdf_mean"]) for r in scored]) - delay)))
        metrics["delay_cov90"] = float(np.mean([float(r["pdf_q05"]) <= d <= float(r["pdf_q95"])
                                                for r, d in zip(scored, delay)]))
    for key in ("delay_cov50", "delay_cov95", "delay_nll", "delay_pit_ks", "delay_explained", "delay_hypotheses"):
        metrics[key] = nan
    if scored:
        value = lambda key: np.array([float(r[key]) for r in scored])
        metrics["delay_cov50"] = float(np.mean((value("pdf_q25") <= delay) & (delay <= value("pdf_q75"))))
        metrics["delay_cov95"] = float(np.mean((value("pdf_q025") <= delay) & (delay <= value("pdf_q975"))))
        metrics["delay_nll"] = float(np.mean(-np.log(np.maximum(value("pdf_near"), 1e-4))))
        pit = np.sort(value("pdf_pit"))
        uniform = (np.arange(pit.size) + 0.5) / pit.size
        metrics["delay_pit_ks"] = float(np.max(np.abs(pit - uniform)))
        metrics["delay_hypotheses"] = float(np.mean(value("pdf_hypotheses")))
        # Per channel: 1 - var(true - predicted mean) / var(true).
        explained, weights = [], []
        for channel in {r["channel"] for r in scored}:
            rows_c = [r for r in scored if r["channel"] == channel]
            d = np.array([float(r["true_delay"]) for r in rows_c])
            m = np.array([float(r["pdf_mean"]) for r in rows_c])
            if d.size > 2 and d.std() > 1e-4:  # [s] constant delays (ideal timing) have nothing to explain
                explained.append(1.0 - (d - m).var() / d.var())
                weights.append(d.size)
        if weights:
            metrics["delay_explained"] = float(np.average(explained, weights=weights))
    for group, channels in DELAY_GROUPS.items():
        crps = [float(r["pdf_crps"]) for r in scored if r["channel"] in channels]
        metrics[f"delay_crps_{group}_ms"] = 1e3 * float(np.mean(crps)) if crps else nan
    identified = [r for r in rows if r["online_new"]]
    new = [r["online_new"] == "1" for r in identified if r["new_sample"] == "1"]
    repeats = [r["online_new"] == "1" for r in identified if r["new_sample"] == "0"]
    metrics["id_missed"] = 100.0 * (1.0 - float(np.mean(new))) if new else nan
    metrics["id_false_new"] = 100.0 * float(np.mean(repeats)) if repeats else nan
    return metrics


def run_case(case, seed, tools, options):
    run_dir = os.path.join(options["out_dir"], case["name"], f"seed{seed}")
    sim_dir = os.path.join(run_dir, "sim")
    os.makedirs(run_dir, exist_ok=True)

    sim_files = [f if os.path.isabs(f) else os.path.join(tools["sim_config_dir"], f) for f in case["sim_config"]]
    if case.get("overlay"):
        overlay_path = os.path.join(run_dir, "overlay.yaml")
        with open(overlay_path, "w") as file:
            yaml.safe_dump(case["overlay"], file)
        sim_files.append(overlay_path)

    sim_command = [tools["sim_cli"]]
    for path in sim_files:
        sim_command += ["-c", path]
    sim_command += ["--seed", str(seed), "--out", sim_dir]
    run(sim_command, os.path.join(run_dir, "sim.log"))

    estimate_path = os.path.join(run_dir, "estimate.csv")
    report_path = os.path.join(run_dir, "delay_report.csv")
    replay_command = [tools["replay"], "--config", options["estimator_config"], "--block", options["estimator_block"],
                      "--data", sim_dir, "--out", estimate_path, "--delay-report", report_path]
    if options["slip_estimator"] == "off":
        replay_command += ["--no-slip-estimator"]
    elif options["slip_estimator"] in ("detector", "filter"):
        replay_command += ["--slip-estimator", options["slip_estimator"]]
    elif options["slip_estimator"] in ("labels", "velocity"):
        replay_command += ["--slip-oracle", options["slip_estimator"]]
    if options["estimator_override"]:
        replay_command += ["--override", yaml.safe_dump(options["estimator_override"], default_flow_style=True).strip()]
    if options.get("gateway_raw"):
        replay_command += ["--gateway-raw"]
    replay_command += options.get("replay_ablation", [])
    if options.get("motor_reports") and not options.get("gateway_raw"):
        replay_command += ["--motor-reports", options["motor_reports"]]
    replay_command += timing_arguments(options["timing_spec"], case, options)
    run(replay_command, os.path.join(run_dir, "replay.log"))

    truth_path = os.path.join(sim_dir, "truth_state.csv")
    metrics = {**evaluate(truth_path, estimate_path, options["metrics"]), **delay_metrics(report_path)}
    if options["plots"]:
        plot_run(truth_path, estimate_path, options["metrics"],
                 f"case {case['name']}, seed {seed}: {case.get('description', '')}",
                 os.path.join(run_dir, "plots.png"))
    return {"case": case["name"], "seed": seed, **metrics}


def summarize(values):
    values = np.array([v for v in values if not math.isnan(v)])
    if not values.size:
        return {"mean": float("nan"), "std": float("nan"), "median": float("nan"),
                "min": float("nan"), "max": float("nan")}
    return {"mean": float(np.mean(values)), "std": float(np.std(values)), "median": float(np.median(values)),
            "min": float(np.min(values)), "max": float(np.max(values))}


def number(value):
    if math.isnan(value):
        return "-"
    return f"{value:.3f}" if abs(value) < 100 else f"{value:.0f}"


def format_tables(cases, summary, with_std):
    lines = []
    for title, metrics in TABLES:
        lines += [f"\n{title}:\n", "| case | " + " | ".join(metrics) + " |", "|---|" + "---|" * len(metrics)]
        for case in cases:
            cells = []
            for metric in metrics:
                s = summary[case["name"]][metric]
                cells.append(number(s["mean"]) + (f" +- {number(s['std'])}" if with_std else ""))
            lines.append(f"| {case['name']} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=os.path.join(
        get_package_share_directory("crawler_estimator_evaluation"), "config", "evaluation.yaml"),
        help="evaluation config (default: the installed evaluation.yaml)")
    parser.add_argument("--gateway-raw", action="store_true",
                        help="replay the simulator's raw gateway output (gateway seq, 0.1 ms stamps) instead of the "
                             "crawler_msgs observations the estimator gets on the robot")
    parser.add_argument("--motor-reports", choices=["encoder", "any"],
                        help="crawler_msgs replay: report a motor when its ticks or rpm changed (encoder, the receiver "
                             "today) or also when its currents or voltages changed (any)")
    parser.add_argument("--ablate", action="append", default=[], choices=["sequence", "change-filter", "fresh", "quantization", "stamp"],
                        help="(observation study) put back one property of the raw gateway output in the crawler_msgs "
                             "replay; may be repeated")
    parser.add_argument("--estimator-config", help="estimator yaml (default: from the evaluation config)")
    parser.add_argument("--cases", help="comma-separated case names (default: all)")
    parser.add_argument("--seeds", help="comma-separated seeds (default: from the evaluation config)")
    parser.add_argument("--out", help="output directory (default: output_dir of the evaluation config)")
    parser.add_argument("--no-plots", action="store_true", help="skip the per-run figures")
    parser.add_argument("--slip-estimator",
                        help="config | off | detector | filter | labels | velocity, or several comma-separated "
                             "(default: slip_estimator of the evaluation config)")
    parser.add_argument("--timing", default="gateway",
                        help="timing variants of the evaluation config, comma-separated (default: gateway)")
    parser.add_argument("--estimator-override", metavar="NAME",
                        help="estimator_overrides entry of the evaluation config merged into the estimator block, "
                             "or none (default: estimator_override of the evaluation config)")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel runs")
    parser.add_argument("--export-config", metavar="FILE",
                        help="only write the estimator yaml of one --timing (with the estimator override) to FILE")
    args = parser.parse_args()

    with open(args.config) as file:
        config = yaml.safe_load(file)
    config_dir = resolve_config_dir(config, args.config)
    seeds = [int(s) for s in args.seeds.split(",")] if args.seeds else config["seeds"]
    cases = config["cases"]
    if args.cases:
        wanted = args.cases.split(",")
        unknown = set(wanted) - {c["name"] for c in cases}
        if unknown:
            sys.exit(f"unknown case(s): {', '.join(sorted(unknown))}")
        cases = [c for c in cases if c["name"] in wanted]

    if "slip_oracle" in config:
        sys.exit("evaluation config: slip_oracle was replaced by slip_estimator "
                 "(config | off | detector | filter | labels | velocity)")
    estimators = (args.slip_estimator or str(config.get("slip_estimator", "config"))).split(",")
    unknown = set(estimators) - set(SLIP_ESTIMATORS)
    if unknown:
        sys.exit(f"unknown slip estimator(s): {', '.join(sorted(unknown))}; choose from {', '.join(SLIP_ESTIMATORS)}")

    timings = args.timing.split(",")
    timing_specs = config.get("timings", {"gateway": {}})
    unknown = set(timings) - set(timing_specs)
    if unknown:
        sys.exit(f"unknown timing(s): {', '.join(sorted(unknown))}; choose from {', '.join(timing_specs)}")
    # Variants: slip estimator x timing; the name is the slip estimator alone with gateway timing only.
    variants = {(estimator if timings == ["gateway"] else f"{estimator}-{timing}"): (estimator, timing)
                for estimator in estimators for timing in timings}

    out_dir = os.path.abspath(args.out or config.get("output_dir", "eval_out"))
    base_options = {
        "estimator_config": os.path.abspath(args.estimator_config) if args.estimator_config else
        os.path.join(config_dir, config["estimator_config"]),
        "estimator_block": config.get("estimator_block", "state_estimator"),
        "plots": config.get("plots", True) and not args.no_plots,
        "metrics": {**DEFAULT_METRICS, **config.get("metrics", {})},
        "config_dir": config_dir,
        "default_delay_pdf": config.get("default_delay_pdf", ""),
        "default_timing_model": config.get("default_timing_model", ""),
        "default_learned_model": config.get("default_learned_model", ""),
        "estimator_override": None,
        "gateway_raw": args.gateway_raw,
        "replay_ablation": [f"--ablate-{name}" for name in args.ablate],
        "motor_reports": args.motor_reports,
    }
    override = args.estimator_override or config.get("estimator_override") or "none"
    if override != "none":
        overrides = config.get("estimator_overrides", {})
        if override not in overrides:
            sys.exit(f"unknown estimator override {override}; choose from none, {', '.join(overrides)}")
        base_options["estimator_override"] = overrides[override]
    if args.export_config:
        if len(timings) != 1:
            sys.exit("--export-config takes one --timing")
        export_config(os.path.abspath(args.export_config), timings[0],
                      {**base_options, "timing_spec": timing_specs[timings[0]] or {}})
        return
    sim_prefix = package_prefix("crawler_sim_core")
    tools = {
        "sim_cli": os.path.join(sim_prefix, "bin", "crawler_sim_cli"),
        "sim_config_dir": os.path.join(sim_prefix, "share", "crawler_sim_core", "config"),
        "replay": os.path.join(package_prefix("crawler_estimator_evaluation"), "bin", "crawler_estimator_replay"),
    }

    summaries = {}
    for name, (estimator, timing) in variants.items():
        options = {**base_options, "slip_estimator": estimator, "timing": timing,
                   "timing_spec": timing_specs[timing] or {},
                   "out_dir": os.path.join(out_dir, name) if len(variants) > 1 else out_dir}
        summaries[name] = evaluate_all(cases, seeds, tools, options, args.jobs)

    names = list(variants)
    if len(names) > 1:
        print(format_comparison(cases, names, summaries))
        with open(os.path.join(out_dir, "comparison.csv"), "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["case", "metric"] + names)
            for case in cases:
                for metric in COMPARISON:
                    writer.writerow([case["name"], metric] +
                                    [summaries[name][case["name"]][metric]["mean"] for name in names])


def evaluate_all(cases, seeds, tools, options, jobs):
    """Runs all cases and seeds with one slip estimator."""
    os.makedirs(options["out_dir"], exist_ok=True)
    override = f" + {options['estimator_override']}" if options["estimator_override"] else ""
    print(f"\nestimator config: {options['estimator_config']}{override}; slip estimator: {options['slip_estimator']}; "
          f"timing: {options['timing']}\n"
          f"cases: {', '.join(c['name'] for c in cases)}; seeds: {seeds}\noutput: {options['out_dir']}", flush=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        futures = [pool.submit(run_case, case, seed, tools, options) for case in cases for seed in seeds]
        runs = [future.result() for future in futures]

    summary = {case["name"]: {m: summarize([r[m] for r in runs if r["case"] == case["name"]]) for m in METRICS}
               for case in cases}

    with open(os.path.join(options["out_dir"], "runs.csv"), "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=["case", "seed"] + METRICS)
        writer.writeheader()
        writer.writerows(runs)
    with open(os.path.join(options["out_dir"], "summary.csv"), "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["case", "description", "metric", "mean", "std", "median", "min", "max", "runs"])
        for case in cases:
            for metric in METRICS:
                s = summary[case["name"]][metric]
                writer.writerow([case["name"], case.get("description", ""), metric, s["mean"], s["std"],
                                 s["median"], s["min"], s["max"], len(seeds)])

    print("\ncases:")
    for case in cases:
        print(f"  {case['name']}: {case.get('description', '')}")
    print(f"\nslip estimator {options['slip_estimator']}, timing {options['timing']}, mean{' +- std' if len(seeds) > 1 else ''} over seeds {seeds}:")
    print(format_tables(cases, summary, with_std=len(seeds) > 1), flush=True)
    return summary


def format_comparison(cases, estimators, summaries):
    """Comparison tables: cases x slip estimators."""
    lines = [f"\ncomparison ({', '.join(estimators)}), mean over the seeds:"]
    for metric in COMPARISON:
        lines += [f"\n{metric}:\n", "| case | " + " | ".join(estimators) + " |", "|---|" + "---|" * len(estimators)]
        for case in cases:
            lines.append(f"| {case['name']} | " +
                         " | ".join(number(summaries[name][case["name"]][metric]["mean"]) for name in estimators) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    main()
