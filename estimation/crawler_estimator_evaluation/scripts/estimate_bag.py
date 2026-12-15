#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Offline estimate of a rosbag: estimate CSV and a figure of the estimated path.

  ros2 run crawler_estimator_evaluation estimate_bag.py BAG [BAG ...] --out DIR
  ros2 run crawler_estimator_evaluation estimate_bag.py BAG --config my_estimator.yaml --override "{context: {mass: 18.0}}"

The bag holds the crawler_msgs observation topics (crawler_tcp_interface's receiver on the robot, or crawler_sim_node).
crawler_estimator_bag replays them through the estimator as the StateEstimatorBlock gets them (record time as arrival,
one update per block period), as fast as the bag can be read. Per bag: DIR/NAME_estimate.csv; for all bags:
DIR/estimated_path.png (path in the hull plane, y up the slope; dashed: 2 sigma of the position at the end).
"""

import argparse
import os
import subprocess
import sys

import numpy as np
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def run_estimator(bag, out_csv, config, overrides):
    binary = os.path.join(get_package_prefix("crawler_estimator_evaluation"), "bin", "crawler_estimator_bag")
    command = [binary, "--config", config, "--bag", bag, "--out", out_csv]
    for override in overrides:
        command += ["--override", override]
    result = subprocess.run(command, stderr=subprocess.PIPE, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode != 0:
        sys.exit(f"crawler_estimator_bag failed on {bag}")


def plot(estimates, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Ellipse

    ink, ink2, grid, line = "#0b0b0b", "#52514e", "#e4e3df", "#2a78d6"
    fig, axes = plt.subplots(1, len(estimates), figsize=(4.2 * len(estimates), 5.2), sharex=True, sharey=True,
                             squeeze=False)
    for ax, (name, e) in zip(axes[0], estimates):
        x, y = e["x"], e["y"]
        ax.plot(x, y, color=line, lw=2, solid_capstyle="round", zorder=3)
        ax.plot(x[0], y[0], "o", ms=9, mfc="white", mec=ink, mew=1.5, zorder=4)
        ax.plot(x[-1], y[-1], "s", ms=9, mfc=ink, mec="white", mew=1.5, zorder=4)
        ax.annotate("start", (x[0], y[0]), xytext=(8, -4), textcoords="offset points", color=ink2, fontsize=9)
        ax.annotate("end", (x[-1], y[-1]), xytext=(8, 4), textcoords="offset points", color=ink2, fontsize=9)
        sx, sy = e["std_x"][-1], e["std_y"][-1]
        ax.add_patch(Ellipse((x[-1], y[-1]), 4 * sx, 4 * sy, fill=False, ec=ink2, ls="--", lw=1, zorder=2))
        length = np.sum(np.hypot(np.diff(x), np.diff(y)))
        ax.set_title(f"{name}\n{e['t'][-1] - e['t'][0]:.0f} s, path {length:.2f} m, end 2σ ±{2 * max(sx, sy):.2f} m",
                     fontsize=10, color=ink, loc="left")
        ax.set_aspect("equal")
        ax.grid(color=grid, lw=0.8)
        ax.set_axisbelow(True)
        for spine in ax.spines.values():
            spine.set_color(grid)
        ax.tick_params(colors=ink2, labelsize=9)
        ax.set_xlabel("x in the hull plane [m]", color=ink2, fontsize=9)
    axes[0][0].set_ylabel("y up the slope [m]", color=ink2, fontsize=9)
    fig.suptitle("Estimated path (offline estimate of the bag; dashed: 2σ at the end)", fontsize=11, color=ink,
                 x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor="#fcfcfb")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bags", nargs="+", help="rosbag2 directories")
    parser.add_argument("--out", default="bag_estimate", help="output directory (default: bag_estimate)")
    parser.add_argument("--config", default=os.path.join(get_package_share_directory("crawler_estimator_bringup"),
                                                         "config", "estimator.yaml"),
                        help="estimator yaml (default: crawler_estimator_bringup's estimator.yaml)")
    parser.add_argument("--override", action="append", default=[],
                        help="YAML map merged into the estimator block config (repeatable)")
    parser.add_argument("--no-plot", action="store_true", help="only the estimate CSVs")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    estimates = []
    for bag in args.bags:
        name = os.path.basename(os.path.normpath(bag))
        out_csv = os.path.join(args.out, f"{name}_estimate.csv")
        run_estimator(bag, out_csv, args.config, args.override)
        estimates.append((name, np.genfromtxt(out_csv, delimiter=",", names=True)))
        print(f"{bag} -> {out_csv}")
    if not args.no_plot:
        figure = os.path.join(args.out, "estimated_path.png")
        plot(estimates, figure)
        print(f"path -> {figure}")


if __name__ == "__main__":
    main()
