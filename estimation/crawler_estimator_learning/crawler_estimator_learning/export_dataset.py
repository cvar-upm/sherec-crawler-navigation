# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Delay dataset from simulated runs with randomized timing.

  ros2 run crawler_estimator_learning export_dataset
  ros2 run crawler_estimator_learning export_dataset --configs 4 --runs-per-config 1 --out delay_dataset_small

Per timing configuration (dataset.yaml: randomization):
  1. a calibration run (its own motion and seed) -> its hardware timing file (calibrate_timing_model.py);
  2. runs with other motions and seeds, replayed through the hardware timing model (with a probability, the
     timing file of another configuration: a calibration error), which exports its online timing features.

Output (<out>):
  dataset.csv.gz (and dataset.parquet with pyarrow): one row per message (or motor track) the filter applies:
    new by the online sample identity. Features: the f_* columns, computed online by TimingFeatures (no truth). Label: residual = true delay
    - mean of the hardware timing model's PDF [s]. Also true_delay, the PDF's statistics, and per run: config,
    run, split (by configuration), matched (own timing file), wet, bitrate, bus_load (background share of the bus).
  configs.yaml: the overlays of every configuration and run.
  config_<n>/timing.yaml, run_<r>/delay_report.csv (and the simulator output with --keep-runs).
"""

import argparse
import concurrent.futures
import os
import shutil
import subprocess
import sys

import numpy as np
import pandas as pd
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory

from crawler_estimator_learning.randomize import background_load, merge, motion_overlay, timing_overlay

LEAKING = {"true_delay", "pdf_pit", "pdf_crps", "pdf_near", "new_sample", "online_new", "residual"}


def package_prefix(package):
    """Install prefix of a package (also plain CMake ones)."""
    try:
        return get_package_prefix(package)
    except PackageNotFoundError:
        for prefix in os.environ.get("CMAKE_PREFIX_PATH", "").split(os.pathsep):
            if prefix and os.path.basename(os.path.normpath(prefix)) == package:
                return prefix
    sys.exit(f"package {package} not found: build the workspace and source install/setup.bash")


def tools():
    sim = package_prefix("crawler_sim_core")
    return {
        "sim_cli": os.path.join(sim, "bin", "crawler_sim_cli"),
        "sim_config_dir": os.path.join(sim, "share", "crawler_sim_core", "config"),
        "replay": os.path.join(get_package_prefix("crawler_estimator_evaluation"), "bin", "crawler_estimator_replay"),
        "calibrate": os.path.join(get_package_prefix("crawler_estimator_evaluation"), "lib",
                                  "crawler_estimator_evaluation", "calibrate_timing_model.py"),
        "estimator_config": os.path.join(get_package_share_directory("crawler_estimator_bringup"), "config",
                                         "estimator.yaml"),
    }


def run(command, log_path):
    with open(log_path, "w") as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed, see {log_path}")


def simulate(tool, directory, sim_files, overlay, seed):
    os.makedirs(directory, exist_ok=True)
    overlay_path = os.path.join(directory, "overlay.yaml")
    with open(overlay_path, "w") as file:
        yaml.safe_dump(overlay, file)
    command = [tool["sim_cli"]]
    for path in sim_files + [overlay_path]:
        command += ["-c", path]
    sim_dir = os.path.join(directory, "sim")
    run(command + ["--seed", str(seed), "--out", sim_dir], os.path.join(directory, "sim.log"))
    return sim_dir


def calibrate(tool, config):
    sim_dir = simulate(tool, config["directory"] + "/calibration", config["sim_files"], config["calibration_overlay"],
                       config["calibration_seed"])
    timing = os.path.join(config["directory"], "timing.yaml")
    run([sys.executable, tool["calibrate"], os.path.join(sim_dir, "truth_timing.csv"), "--out", timing],
        os.path.join(config["directory"], "calibrate.log"))
    return timing


def replay_run(tool, settings, item):
    sim_dir = simulate(tool, item["directory"], item["sim_files"], item["overlay"], item["seed"])
    report = os.path.join(item["directory"], "delay_report.csv")
    model = {"type": "hardware", "timing_file": item["timing_file"], "export_features": True}
    run([tool["replay"], "--config", settings["estimator_config"], "--block", settings["estimator_block"],
         "--data", sim_dir, "--out", os.path.join(item["directory"], "estimate.csv"), "--backend", "fixed_lag",
         "--override", yaml.safe_dump({"delay_model": model}, default_flow_style=True).strip(),
         "--delay-report", report], os.path.join(item["directory"], "replay.log"))
    rows = pd.read_csv(report)
    # What the filter applies: new by the online identity (not by the truth).
    rows = rows[(rows["online_new"] == 1) & rows["pdf_mean"].notna()].copy()
    rows["residual"] = rows["true_delay"] - rows["pdf_mean"]
    for key in ("config", "run", "split", "matched", "wet", "bitrate", "bus_load"):
        rows[key] = item[key]
    if not settings["keep_runs"]:
        shutil.rmtree(sim_dir)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=os.path.join(get_package_share_directory("crawler_estimator_learning"),
                                                         "config", "dataset.yaml"),
                        help="dataset config (default: the installed dataset.yaml)")
    parser.add_argument("--out", help="output directory (default: output_dir of the config)")
    parser.add_argument("--configs", type=int, help="timing configurations (default: from the config)")
    parser.add_argument("--runs-per-config", type=int, help="runs per configuration (default: from the config)")
    parser.add_argument("--keep-runs", action="store_true", help="keep the simulator output of the runs")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel simulations")
    args = parser.parse_args()

    with open(args.config) as file:
        spec = yaml.safe_load(file)
    tool = tools()
    out = os.path.abspath(args.out or spec["output_dir"])
    os.makedirs(out, exist_ok=True)
    configs = args.configs or spec["configs"]
    runs = args.runs_per_config or spec["runs_per_config"]
    settings = {"estimator_config": spec.get("estimator_config") or tool["estimator_config"],
                "estimator_block": spec.get("estimator_block", "state_estimator"), "keep_runs": args.keep_runs}
    random = spec["randomization"]

    # Configurations and their splits.
    rng = np.random.default_rng(spec["seed"])
    order = rng.permutation(configs)
    fractions = spec["splits"]
    train_end = int(round(fractions["train"] * configs))
    validation_end = train_end + int(round(fractions["validation"] * configs))
    split_of = {int(c): ("train" if i < train_end else "validation" if i < validation_end else "test")
                for i, c in enumerate(order)}
    plans = []
    for c in range(configs):
        crng = np.random.default_rng([spec["seed"], c])
        timing = timing_overlay(crng, random)
        wet = bool(crng.random() < random["wet_patch_probability"])
        sim_files = [os.path.join(tool["sim_config_dir"], "default.yaml")]
        if wet:
            sim_files.append(os.path.join(tool["sim_config_dir"], "scenarios", "wet_patch.yaml"))
        plans.append({
            "config": c, "split": split_of[c], "wet": wet, "sim_files": sim_files, "timing": timing,
            "bitrate": timing["communication"]["can_bus"]["bitrate"],
            "bus_load": background_load(timing["communication"]["can_bus"]),
            "directory": os.path.join(out, f"config_{c}"),
            "calibration_overlay": merge(timing, motion_overlay(crng, random, spec["calibration_duration"])),
            "calibration_seed": 100000 + c,
            "runs": [{"motion": motion_overlay(crng, random, spec["run_duration"]), "seed": 1000 * c + r,
                      "mismatch": bool(crng.random() < spec["mismatch_probability"]),
                      "other": int(crng.integers(configs))} for r in range(runs)],
        })

    print(f"{configs} timing configurations x {runs} runs -> {out}", flush=True)
    def calibrated(config):
        try:
            return calibrate(tool, config)
        except RuntimeError as error:
            print(f"configuration {config['config']} skipped: {error}", flush=True)
            return None

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        timings = list(pool.map(calibrated, plans))
    usable = [c for c in range(configs) if timings[c]]
    print(f"calibrated {len(usable)} of {configs} configurations", flush=True)

    items = []
    for config in plans:
        if not timings[config["config"]]:
            continue
        for r, plan in enumerate(config["runs"]):
            others = [c for c in usable if c != config["config"]]
            other = others[plan["other"] % len(others)] if others else config["config"]
            matched = not plan["mismatch"] or not others
            items.append({
                "config": config["config"], "run": r, "split": config["split"], "wet": config["wet"],
                "bitrate": config["bitrate"], "bus_load": config["bus_load"], "matched": matched, "sim_files": config["sim_files"],
                "overlay": merge(config["timing"], plan["motion"]), "seed": plan["seed"],
                "timing_file": timings[config["config"] if matched else other],
                "directory": os.path.join(config["directory"], f"run_{r}"),
            })
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        tables = list(pool.map(lambda item: replay_run(tool, settings, item), items))
    data = pd.concat(tables, ignore_index=True)

    features = [c for c in data.columns if c.startswith("f_")]
    assert not LEAKING & set(features), "a truth column among the features"
    data.to_csv(os.path.join(out, "dataset.csv.gz"), index=False)
    try:
        data.to_parquet(os.path.join(out, "dataset.parquet"), index=False)
    except ImportError:
        pass
    with open(os.path.join(out, "configs.yaml"), "w") as file:
        yaml.safe_dump({"spec": spec, "configs": [{k: v for k, v in config.items() if k != "directory"}
                                                  for config in plans]}, file)
    counts = data.groupby("split")["config"].nunique().to_dict()
    print(f"{len(data)} rows, {len(features)} features, configurations per split {counts}")


if __name__ == "__main__":
    main()
