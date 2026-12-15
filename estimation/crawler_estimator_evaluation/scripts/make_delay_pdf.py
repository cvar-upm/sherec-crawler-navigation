#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Delay PDFs per channel from a simulator timing truth, for the fixed-lag delay model (estimator.yaml delay_model).

  ros2 run crawler_estimator_evaluation make_delay_pdf.py SIM_DIR/truth_timing.csv --out delay_pdf.yaml

Delay = gateway stamp - sampling time, at the first arrival of each sample (repeats are not new samples).
Sensor filters are not delays: they are in the measurement models (estimator.yaml).
Histogram with bins of --bin-width; each bin is one hypothesis at its centre.
"""

import argparse
import csv
import math
import os
import sys

CHANNELS = ["gyro", "accel", "inclinometer", "inclinometer_accel", "motor_encoder_l", "motor_encoder_r"]


def first_arrival_delays(path):
    delays = {channel: [] for channel in CHANNELS}
    seen = set()
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            channel = row["channel"]
            key = (channel, row["measurement_id"])
            if channel not in delays or key in seen:
                continue
            seen.add(key)
            delays[channel].append(float(row["stamp"]) - float(row["t_s"]))
    return delays


def histogram(delays, bin_width):
    counts = {}
    for delay in delays:
        index = max(0, math.floor(delay / bin_width))
        counts[index] = counts.get(index, 0) + 1
    centres = [(index + 0.5) * bin_width for index in sorted(counts)]
    probabilities = [counts[index] / len(delays) for index in sorted(counts)]
    return centres, probabilities


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("timing", help="truth_timing.csv of crawler_sim_cli")
    parser.add_argument("--out", required=True, help="delay PDF yaml to write")
    parser.add_argument("--bin-width", type=float, default=0.001, help="[s] (default 0.001)")
    args = parser.parse_args()

    delays = first_arrival_delays(args.timing)
    missing = [channel for channel in CHANNELS if not delays[channel]]
    if missing:
        sys.exit("no samples of " + ", ".join(missing))

    lines = [
        "# Delay PDFs per channel: delay = gateway stamp - sampling time [s], first arrival of each sample.",
        "# Made by make_delay_pdf.py from " + os.path.join(*os.path.abspath(args.timing).split(os.sep)[-3:]),
        f"bin_width: {args.bin_width:g}",
        "channels:",
    ]
    for channel in CHANNELS:
        values = delays[channel]
        mean = sum(values) / len(values)
        std = math.sqrt(sum((d - mean) ** 2 for d in values) / len(values))
        centres, probabilities = histogram(values, args.bin_width)
        lines += [
            f"  {channel}:",
            f"    samples: {len(values)}",
            f"    mean: {mean:.6f}",
            f"    std: {std:.6f}",
            "    delay: [" + ", ".join(f"{c:.6f}" for c in centres) + "]",
            "    probability: [" + ", ".join(f"{p:.6g}" for p in probabilities) + "]",
        ]
        print(f"{channel:20s} {len(values):6d} samples, mean {1e3 * mean:6.2f} ms, std {1e3 * std:6.2f} ms, "
              f"{len(centres)} bins")
    with open(args.out, "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
