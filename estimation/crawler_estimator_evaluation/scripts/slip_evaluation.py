# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Slip estimation metrics (used by evaluate_offline.py).

  slip_precision, slip_recall, slip_f1, slip_f1_l/_r/_both   detection against the truth labels
  slip_recall_severe     recall of |slip velocity| > severe_slip
  slip_false_rate        flagged share of the time without slip
  slip_entry_delay, slip_exit_delay   [s]
  slipv_rmse, slipv_rmse_slip, slipv_nll, slipv_cov1/2/3   slip velocity error, likelihood, coverage
  ground_rmse_raw, ground_rmse   ground speed error without / with the slip correction [m/s]
"""

import numpy as np

METRICS = [
    "slip_precision", "slip_recall", "slip_f1", "slip_f1_l", "slip_f1_r", "slip_f1_both",
    "slip_recall_severe", "slip_false_rate", "slip_entry_delay", "slip_exit_delay",
    "slipv_rmse", "slipv_rmse_slip", "slipv_nll", "slipv_cov1", "slipv_cov2", "slipv_cov3",
    "ground_rmse_raw", "ground_rmse",
]
TABLES = [
    ("slip detection (truth labels; F1 per track and for both at once)",
     ["slip_precision", "slip_recall", "slip_f1", "slip_f1_l", "slip_f1_r", "slip_f1_both",
      "slip_recall_severe", "slip_false_rate", "slip_entry_delay", "slip_exit_delay"]),
    ("slip velocity [m/s] (coverage calibrated: 0.68 / 0.95 / 0.997) and ground speed [m/s]",
     ["slipv_rmse", "slipv_rmse_slip", "slipv_nll", "slipv_cov1", "slipv_cov2", "slipv_cov3",
      "ground_rmse_raw", "ground_rmse"]),
]
DEFAULTS = {"slip_variance_floor": 1.0e-4, "severe_slip": 0.05, "nominal_track_separation": None,
            "track_slip_velocity": 0.01}
ESTIMATE_COLUMNS = ["slip_p_l", "slip_p_r", "slip_v_l", "slip_v_r", "slip_var_l", "slip_var_r", "track_l", "track_r"]


def nominal_slip(truth, settings):
    """Truth track slip relative to the nominal skid-steer kinematics: ground speed u -+ r B/2 with the effective
    track separation B = nominal_track_separation, so that the skid of a normal turn is no slip; the labels again
    |slip velocity| > track_slip_velocity (as the simulator's). Unset: the simulator's slip (geometric B)."""
    separation = settings.get("nominal_track_separation")
    if not separation:
        return truth
    truth = dict(truth)
    for side, sign in (("l", -1.0), ("r", 1.0)):
        ground = truth["u"] + sign * 0.5 * separation * truth["r"]
        truth["ground_speed_" + side] = ground
        truth["slip_velocity_" + side] = truth["track_speed_" + side] - ground
        truth["label_slip_" + side] = (np.abs(truth["slip_velocity_" + side]) >
                                       settings["track_slip_velocity"]).astype(float)
    return truth


def truth_on_grid(truth, t):
    """Per-track truth on the grid: slip velocity, ground speed, label."""
    g = {}
    for side in ("l", "r"):
        g["slip_" + side] = np.interp(t, truth["t"], truth["slip_velocity_" + side])
        g["ground_" + side] = np.interp(t, truth["t"], truth["ground_speed_" + side])
        g["label_" + side] = np.interp(t, truth["t"], truth["label_slip_" + side]) > 0.5
    return g


def _ratio(numerator, denominator):
    return float(numerator / denominator) if denominator else float("nan")


def _f1(precision, recall):
    if np.isnan(precision) or np.isnan(recall) or precision + recall == 0.0:
        return float("nan")
    return 2.0 * precision * recall / (precision + recall)


def _near(label, margin):
    """Grid points within `margin` points of a set label."""
    return np.convolve(label.astype(float), np.ones(2 * margin + 1), mode="same") > 0


def _counts(flag, label, margin):
    near = _near(label, margin)
    return {"tp": np.sum(flag & label), "fp": np.sum(flag & ~near), "positives": np.sum(label),
            "quiet": np.sum(~near)}


def _delays(t, flag, label, margin):
    """Entry and exit delays of the slip intervals of one label that the flag detected."""
    entry, exit_ = [], []
    n = t.size
    edges = np.diff(np.concatenate(([0], label.astype(int), [0])))
    for begin, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        found = np.flatnonzero(flag[begin:min(end + margin, n)])
        if not found.size:
            continue
        entry.append(t[begin + found[0]] - t[begin])
        off = begin + found[-1]
        while off < n and flag[off]:
            off += 1
        exit_.append(t[min(off, n - 1)] - t[min(end, n - 1)])
    return entry, exit_


def slip_metrics(t, truth, e, settings):
    """All slip metrics of one run; NaN when the estimate has no slip columns."""
    if any(column not in e for column in ESTIMATE_COLUMNS):
        return {metric: float("nan") for metric in METRICS}
    settings = {**DEFAULTS, **settings}
    margin = int(round(settings["slip_margin"] * settings["grid_rate"]))

    flags = {side: e["slip_p_" + side] > 0.5 for side in ("l", "r")}
    labels = {side: truth["label_" + side] for side in ("l", "r")}
    per_side = {side: _counts(flags[side], labels[side], margin) for side in ("l", "r")}
    both = _counts(flags["l"] & flags["r"], labels["l"] & labels["r"], margin)

    def f1_of(c):
        return _f1(_ratio(c["tp"], c["tp"] + c["fp"]), _ratio(c["tp"], c["positives"]))

    pooled = {key: per_side["l"][key] + per_side["r"][key] for key in per_side["l"]}
    precision = _ratio(pooled["tp"], pooled["tp"] + pooled["fp"])
    recall = _ratio(pooled["tp"], pooled["positives"])

    severe_hits = severe = 0
    entry, exit_ = [], []
    for side in ("l", "r"):
        is_severe = np.abs(truth["slip_" + side]) > settings["severe_slip"]
        severe_hits += np.sum(flags[side] & is_severe)
        severe += np.sum(is_severe)
        side_entry, side_exit = _delays(t, flags[side], labels[side], margin)
        entry += side_entry
        exit_ += side_exit

    # Slip velocity: both tracks pooled.
    error = np.concatenate([e["slip_v_" + side] - truth["slip_" + side] for side in ("l", "r")])
    variance = np.concatenate([e["slip_var_" + side] for side in ("l", "r")]) + settings["slip_variance_floor"]
    slipping = np.concatenate([labels["l"], labels["r"]])
    sigmas = np.abs(error) / np.sqrt(variance)
    nll = 0.5 * (np.log(2.0 * np.pi * variance) + error ** 2 / variance)

    raw = np.concatenate([e["track_" + side] - truth["ground_" + side] for side in ("l", "r")])
    corrected = np.concatenate([e["track_" + side] - e["slip_v_" + side] - truth["ground_" + side]
                                for side in ("l", "r")])

    def rms(values):
        return float(np.sqrt(np.mean(values ** 2))) if values.size else float("nan")

    return {
        "slip_precision": precision,
        "slip_recall": recall,
        "slip_f1": _f1(precision, recall),
        "slip_f1_l": f1_of(per_side["l"]),
        "slip_f1_r": f1_of(per_side["r"]),
        "slip_f1_both": f1_of(both),
        "slip_recall_severe": _ratio(severe_hits, severe),
        "slip_false_rate": _ratio(pooled["fp"], pooled["quiet"]),
        "slip_entry_delay": float(np.mean(entry)) if entry else float("nan"),
        "slip_exit_delay": float(np.mean(exit_)) if exit_ else float("nan"),
        "slipv_rmse": rms(error),
        "slipv_rmse_slip": rms(error[slipping]),
        "slipv_nll": float(np.mean(nll)),
        "slipv_cov1": float(np.mean(sigmas <= 1.0)),
        "slipv_cov2": float(np.mean(sigmas <= 2.0)),
        "slipv_cov3": float(np.mean(sigmas <= 3.0)),
        "ground_rmse_raw": rms(raw),
        "ground_rmse": rms(corrected),
    }
