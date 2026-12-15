# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Ratios of the recordings for randomized physics (Phase H): do the sampled ranges contain the real robot?

  ros2 run crawler_estimator_learning physics_ratios
  ros2 run crawler_estimator_learning physics_ratios --samples 100 --out physics_ratios

Per random robot and hull (physics.yaml, without patches) the motion of the recordings on a vertical wall:
climbing and descending at 0.1 m/s, turning in place at +-0.245 m/s track speed. From the truth: the turn ratio
yaw rate * B / (v_R - v_L), and the mean |current| turning / climbing and descending / climbing (the same
ratios as from the recordings, where the speeds come from the encoder counts).

Output (<out>): ratios.csv (one row per sample: context and ratios), summary.md (quantiles and the share of
samples within each recorded range; the recorded point in the ratios standardized by the samples: distance to the
nearest sample against the median nearest-neighbour spacing, and whether it is inside their convex hull, i.e.
interpolation, not extrapolation).

Samples that cannot turn in place are excluded by the sampling (min_turn_margin); the three ratios mainly measure
the sideways friction ratio k (turn ratio), k * traction margin (turn current) and the gear efficiency (descent).
"""

import argparse
import concurrent.futures
import os

import numpy as np
import pandas as pd
import yaml
from ament_index_python.packages import get_package_share_directory

from crawler_estimator_learning.export_dataset import simulate, tools
from crawler_estimator_learning.randomize import merge, physics_overlay

MOTION = {
    "simulation": {"duration": 14.0},
    "communication": {"mode": "ideal"},
    "surface": {"inclination_deg": 90.0},
    "robot": {"initial_pose": {"x": 0.0, "y": 0.0, "yaw_deg": 90.0}},  # facing up
    "command": {"segments": [{"duration": 1.0, "v": 0.0, "w": 0.0}, {"duration": 3.0, "v": 0.1, "w": 0.0},
                             {"duration": 1.0, "v": 0.0, "w": 0.0}, {"duration": 3.0, "v": -0.1, "w": 0.0},
                             {"duration": 1.0, "v": 0.0, "w": 0.0}, {"duration": 1.0, "v": 0.0, "w": 1.633},
                             {"duration": 1.0, "v": 0.0, "w": 0.0}, {"duration": 1.0, "v": 0.0, "w": -1.633},
                             {"duration": 2.0, "v": 0.0, "w": 0.0}]},
}
RATIOS = ("turn_ratio", "turn_current_ratio", "down_current_ratio")


def ratios(truth, separation):
    """The recorded ratios from a truth table of the motion above."""
    left, right, t = truth["track_speed_l"], truth["track_speed_r"], truth["t"]
    current = 0.5 * (truth["current_l"].abs() + truth["current_r"].abs())
    up = (t > 2.0) & (t < 4.0)
    down = (t > 6.0) & (t < 8.0)
    turn = ((left + right).abs() < 0.03) & ((right - left).abs() > 0.3)
    difference = (right - left)[turn]
    return {
        "turn_ratio": float(np.sum(separation * truth["r"][turn] * difference) / np.sum(difference ** 2)),
        "turn_current_ratio": float(current[turn].mean() / current[up].mean()),
        "down_current_ratio": float(current[down].mean() / current[up].mean()),
        "slid": float(truth["label_sliding"].mean()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=os.path.join(get_package_share_directory("crawler_estimator_learning"),
                                                         "config", "physics.yaml"),
                        help="physics randomization (default: the installed physics.yaml)")
    parser.add_argument("--samples", type=int, default=50)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", default="physics_ratios")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel simulations")
    args = parser.parse_args()

    with open(args.config) as file:
        spec = yaml.safe_load(file)
    spec = {**spec, "patches": None}  # the plate only, as in the recordings
    tool = tools()
    out = os.path.abspath(args.out)
    os.makedirs(out, exist_ok=True)
    default = os.path.join(tool["sim_config_dir"], "default.yaml")

    def sample(i):
        overlay, context = physics_overlay(np.random.default_rng([args.seed, i]), spec)
        directory = os.path.join(out, f"sample_{i}")
        sim_dir = simulate(tool, directory, [default], merge(overlay, MOTION), args.seed)
        row = {"sample": i, **{k: v for k, v in context.items() if k != "patch_margins"}}
        row.update(ratios(pd.read_csv(os.path.join(sim_dir, "truth_state.csv")), spec["robot"]["track_separation"]))
        return row

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        table = pd.DataFrame(list(pool.map(sample, range(args.samples))))
    table.to_csv(os.path.join(out, "ratios.csv"), index=False)

    recorded = spec["recorded"]
    inside = np.ones(len(table), dtype=bool)
    lines = [f"# Physics ratios: {args.samples} samples of {args.config}", "",
             "| ratio | recorded | 5 % | 50 % | 95 % | share within the recorded range |", "|---|---|---|---|---|---|"]
    for name in RATIOS:
        low, high = recorded[name]
        within = (table[name] >= low) & (table[name] <= high)
        inside &= within.to_numpy()
        q = table[name].quantile([0.05, 0.5, 0.95])
        lines.append(f"| {name} | {low}-{high} | {q[0.05]:.3f} | {q[0.5]:.3f} | {q[0.95]:.3f} | {within.mean():.2f} |")
    valid = table.dropna(subset=list(RATIOS))
    points = valid[list(RATIOS)].to_numpy()
    centre, scale = points.mean(axis=0), points.std(axis=0)
    standardized = (points - centre) / scale
    recorded_point = (np.array([np.mean(recorded[name]) for name in RATIOS]) - centre) / scale
    nearest = np.linalg.norm(standardized - recorded_point, axis=1).min()
    spacing = np.median([np.partition(np.linalg.norm(standardized - p, axis=1), 1)[1] for p in standardized])
    try:
        from scipy.spatial import Delaunay
        hull = "inside" if Delaunay(standardized).find_simplex(recorded_point) >= 0 else "outside"
    except ImportError:
        hull = "unknown (no scipy)"
    lines += ["", f"Within all recorded ranges: {inside.mean():.2f} ({inside.sum()} samples).",
              f"Recorded point (standardized ratios): nearest sample {nearest:.2f}, median sample spacing {spacing:.2f}, "
              f"{hull} the convex hull of the samples.",
              f"Sliding in the motion (share of the time > 0.01): {(table['slid'] > 0.01).mean():.2f} of the samples."]
    with open(os.path.join(out, "summary.md"), "w") as file:
        file.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
