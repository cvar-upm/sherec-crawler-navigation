#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Hardware timing model parameters from a simulator calibration run (estimator.yaml delay_model, type hardware).

  ros2 run crawler_estimator_evaluation calibrate_timing_model.py SIM_DIR/truth_timing.csv --out timing.yaml

Per channel, from the first arrival of each sample (repeats are not new samples):
  period      of the periodic event (the read)          median t_r interval
  sample_age  sampling -> read          uniform          t_r - t_s
  device      read -> queued            least + idle + gamma   t_q - t_r
  bus_wait    queued -> on the bus      idle + gamma     t_tx - t_q
  frame       on the bus                constant         t_g - t_tx
  gateway     received -> stamped       idle + gamma     t_stamp - t_g (below 0.5 ms: idle)
  offset_std  std of the median transport (read -> stamp) over windows of --window samples
  offset_walk random walk of that median [s/sqrt(s)], from its changes between successive windows
The gateway floors its stamps to --stamp-resolution. Motors also get the hardware's --counts-per-rev and
--velocity-window (encoder clock). On the robot these values come from the hardware instead.
"""

import argparse
import csv
import os

import numpy as np

CHANNELS = ["gyro", "accel", "inclinometer", "inclinometer_accel", "motor_encoder_l", "motor_encoder_r"]
TIMES = ["t_s", "t_r", "t_q", "t_tx", "t_g", "t_stamp"]
IDLE = 1e-6          # [s] shorter waits count as none
GATEWAY_IDLE = 5e-4  # [s] the gateway: only its rare long holds
DEVICE_IDLE = 1e-4   # [s] the device: above its least latency


def first_arrivals(path):
    times = {channel: [] for channel in CHANNELS}
    seen = set()
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            key = (row["channel"], row["measurement_id"])
            if row["channel"] not in times or key in seen:
                continue
            seen.add(key)
            times[row["channel"]].append([float(row[name]) for name in TIMES])
    return {channel: np.array(rows) for channel, rows in times.items()}


def uniform(values):
    low, high = np.percentile(values, [0.5, 99.5])
    if high - low < 1e-4:
        return f"{{constant: {0.5 * (low + high):.6f}}}"
    return f"{{uniform: [{low:.6f}, {high:.6f}]}}"


def waiting(values, threshold=IDLE, shift=0.0):
    idle = float(np.mean(values - shift < threshold))
    busy = values[values - shift >= threshold] - shift
    shifted = f"shift: {shift:.6f}, " if shift else ""
    if busy.size < 5:
        return f"{{{shifted}constant: 0.0}}"
    return f"{{{shifted}idle: {idle:.4f}, gamma: [{busy.mean():.6f}, {busy.std():.6f}]}}"


def least_plus_waiting(values):
    return waiting(values, DEVICE_IDLE, float(np.percentile(values, 0.5)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("timing", help="truth_timing.csv of crawler_sim_cli")
    parser.add_argument("--out", required=True, help="timing yaml to write")
    parser.add_argument("--stamp-resolution", type=float, default=0.001, help="[s] of the gateway stamps")
    parser.add_argument("--window", type=int, default=50, help="samples, the lattice_window of the estimator")
    parser.add_argument("--counts-per-rev", type=float, default=16384, help="motor encoder (default 16384)")
    parser.add_argument("--velocity-window", type=float, default=0.2,
                        help="[s] twice the lag of the drivers' speed estimate (default 0.2: a 0.1 s mean, updated "
                             "every 0.1 s and held, as in the recordings and the simulator)")
    args = parser.parse_args()

    data = first_arrivals(args.timing)
    lines = [
        "# Hardware timing per channel [s] (HardwareTimingModel): sampling -> read (periodic) -> gateway stamp.",
        "# Made by calibrate_timing_model.py from " + os.path.join(*os.path.abspath(args.timing).split(os.sep)[-3:]),
        f"stamp_resolution: {args.stamp_resolution:g}",
        "channels:",
    ]
    for channel in CHANNELS:
        t = data[channel]
        if t.size == 0:
            raise SystemExit(f"no samples of {channel}")
        reads = np.diff(t[:, 1])
        period = float(np.median(reads[reads > 0]))
        transport = (t[:, 5] - t[:, 1])  # read -> stamped, before the rounding
        medians = [np.median(transport[i:i + args.window]) for i in range(max(1, transport.size - args.window))]
        # Successive windows: change of the median over the time between their centres.
        starts = range(0, transport.size - args.window + 1, args.window)
        centre = np.array([np.mean(t[i:i + args.window, 1]) for i in starts])
        median = np.array([np.median(transport[i:i + args.window]) for i in starts])
        walk = float(np.std(np.diff(median) / np.sqrt(np.diff(centre)))) if median.size > 2 else 0.0
        lines += [
            f"  {channel}:",
            f"    period: {period:.6f}",
            f"    offset_std: {float(np.std(medians)):.6f}",
            f"    offset_walk: {walk:.6f}",
            f"    sample_age: {uniform(t[:, 1] - t[:, 0])}",
            f"    device: {least_plus_waiting(t[:, 2] - t[:, 1])}",
            f"    bus_wait: {waiting(t[:, 3] - t[:, 2])}",
            f"    frame: {{constant: {float(np.mean(t[:, 4] - t[:, 3])):.6f}}}",
            f"    gateway: {waiting(t[:, 5] - t[:, 4], GATEWAY_IDLE)}",
        ]
        if channel.startswith("motor"):
            lines += [f"    counts_per_rev: {args.counts_per_rev:g}", f"    velocity_window: {args.velocity_window:g}"]
        print(f"{channel:20s} {t.shape[0]:6d} samples, period {1e3 * period:.2f} ms")
    with open(args.out, "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
