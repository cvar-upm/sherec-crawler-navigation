# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Train the learned delay residual: per sensor group, a discrete distribution of the dynamic residual given the
online timing features (an ensemble of MLPs, softmax over residual bins, averaged; each member on a bootstrap
of the train configurations, so the members disagree, and the distribution widens, away from the timings they
saw).

  ros2 run crawler_estimator_learning train_delay_model delay_dataset

Target: dynamic = residual - its median over the run and channel (the level, a calibration error, is left to
the online offset estimation). Online, the delay PDF is the mean of the hardware model's PDF + this
distribution, mixed with the hardware model's PDF (weight fitted on the validation runs with their own timing
file: the tails the network has not seen). Trained on the train configurations, stopped on the validation ones,
scored on the test ones against
  hardware   the hardware model's PDF
  marginal   hardware mean + the residual histogram of the group (no features)
  boosting   hardware mean + a gradient-boosting mean + the histogram of its train residuals
with log score (-log P(|D - d| <= width / 2), at the bin width), CRPS, 50 / 90 / 95 % central interval coverage (the
intervals widened by half a bin: discrete PDFs),
the PIT's distance from uniform (Kolmogorov-Smirnov) and std (the mixture: log score only, the dataset has only the
hardware PDF's statistics); by timing file, load and encoder side.

Output (<dataset>/model or --out): delay_model.yaml (for delay_model.type learned), report.md.
"""

import argparse
import os

import numpy as np
import pandas as pd
import torch
import yaml
from ament_index_python.packages import get_package_share_directory
from sklearn.ensemble import HistGradientBoostingRegressor

from crawler_estimator_learning.analyze_dataset import GROUPS, LOADS, load, markdown

MIN_NEAR = 1e-4  # log score floor
HARDWARE_WEIGHTS = (0.0, 0.01, 0.02, 0.05, 0.1, 0.2, 0.3, 0.5)  # candidates of the mixture


def soft_labels(values, first, width, count):
    """Each value split between its two neighbouring bin centers (the outer ones take the tails)."""
    t = np.clip((values - first) / width, 0.0, count - 1.0)
    low = np.minimum(np.floor(t).astype(int), count - 2)
    frac = t - low
    labels = np.zeros((len(values), count), dtype=np.float32)
    labels[np.arange(len(values)), low] = 1.0 - frac
    labels[np.arange(len(values)), low + 1] += frac
    return labels


class Inputs:
    """Feature transform: asinh((x - median) / scale), missing values 0 plus an indicator."""

    def __init__(self, rows, features):
        values = rows[features]
        self.features = features
        self.median = values.median().fillna(0.0).to_numpy()
        iqr = (values.quantile(0.75) - values.quantile(0.25)).to_numpy()
        std = values.std().fillna(0.0).to_numpy()
        self.scale = np.where(iqr > 1e-12, iqr, np.where(std > 1e-12, std, 1.0))
        self.missing = [i for i, f in enumerate(features) if values[f].isna().any()]

    def __call__(self, rows):
        x = rows[self.features].to_numpy(dtype=np.float64)
        nan = np.isnan(x)
        z = np.arcsinh((x - self.median) / self.scale)
        z[nan] = 0.0
        return np.hstack([z, nan[:, self.missing].astype(np.float64)]).astype(np.float32)

    def to_yaml(self):
        return {"features": list(self.features), "median": self.median.tolist(), "scale": self.scale.tolist(),
                "missing": [self.features[i] for i in self.missing]}


def network(inputs, hidden, outputs):
    layers, width = [], inputs
    for size in hidden:
        layers += [torch.nn.Linear(width, size), torch.nn.ReLU()]
        width = size
    layers.append(torch.nn.Linear(width, outputs))
    return torch.nn.Sequential(*layers)


def train(spec, x, y, x_val, y_val, seed):
    torch.manual_seed(seed)
    model = network(x.shape[1], spec["hidden"], y.shape[1])
    optimizer = torch.optim.AdamW(model.parameters(), lr=spec["learning_rate"], weight_decay=spec["weight_decay"])
    x, y = torch.from_numpy(x), torch.from_numpy(y)
    x_val, y_val = torch.from_numpy(x_val), torch.from_numpy(y_val)

    def loss(xb, yb):
        return -(yb * torch.log_softmax(model(xb), dim=1)).sum(dim=1).mean()

    best, best_state, waited, history = np.inf, None, 0, []
    for epoch in range(spec["epochs"]):
        model.train()
        order = torch.randperm(len(x))
        for start in range(0, len(x), spec["batch"]):
            batch = order[start:start + spec["batch"]]
            optimizer.zero_grad()
            value = loss(x[batch], y[batch])
            value.backward()
            optimizer.step()
        model.eval()
        with torch.no_grad():
            validation = float(loss(x_val, y_val))
        history.append(validation)
        if validation < best - 1e-4:
            best, waited = validation, 0
            best_state = {k: v.clone() for k, v in model.state_dict().items()}
        else:
            waited += 1
            if waited >= spec["patience"]:
                break
    model.load_state_dict(best_state)
    model.eval()
    return model, history


def predict(members, x):
    """Mean of the members' distributions."""
    with torch.no_grad():
        x = torch.from_numpy(x)
        return np.mean([torch.softmax(member(x), dim=1).numpy() for member in members], axis=0)


def bootstrap(rows, rng):
    """Rows of the configurations drawn with replacement (the configurations are the samples of the timing)."""
    configs = rows["config"].unique()
    by_config = dict(tuple(rows.groupby("config")))
    return pd.concat([by_config[c] for c in rng.choice(configs, size=len(configs), replace=True)])


def scores(probabilities, centers, truth, width):
    """Per row: probability near the truth, CRPS, inside the central intervals, PIT, std. Centers ascending per
    row."""
    near = (probabilities * (np.abs(centers - truth[:, None]) <= 0.5 * width + 1e-9)).sum(axis=1)
    to_truth = (probabilities * np.abs(centers - truth[:, None])).sum(axis=1)
    cdf = np.cumsum(probabilities, axis=1)
    spread = 2.0 * (cdf[:, :-1] * (1.0 - cdf[:, :-1]) * np.diff(centers, axis=1)).sum(axis=1)
    rows = np.arange(len(truth))

    def quantile(p):
        return centers[rows, np.argmax(cdf >= p - 1e-12, axis=1)]

    covered = {f"covered{c}": (truth >= quantile(0.5 - c / 200) - 0.5 * width) &
               (truth <= quantile(0.5 + c / 200) + 0.5 * width) for c in (50, 90, 95)}
    pit = (probabilities * ((centers < truth[:, None]) + 0.5 * (np.abs(centers - truth[:, None]) < 1e-9))).sum(axis=1)
    mean = (probabilities * centers).sum(axis=1)
    std = np.sqrt(np.maximum(0.0, (probabilities * centers ** 2).sum(axis=1) - mean ** 2))
    return pd.DataFrame({"near": near, "crps": to_truth - 0.5 * spread, **covered, "pit": pit, "std": std})


def log_score(near):
    return -np.log(np.maximum(near, MIN_NEAR)).mean()


def hardware_weight(model, inputs, rows, offsets, width):
    """Weight of the hardware PDF in the mixture: best log score on these rows."""
    centers = np.maximum(0.0, rows["pdf_mean"].to_numpy()[:, None] + offsets[None, :])
    near = scores(predict(model, inputs(rows)), centers, rows["true_delay"].to_numpy(), width)["near"].to_numpy()
    hardware = rows["pdf_near"].to_numpy()
    return min(HARDWARE_WEIGHTS, key=lambda w: log_score((1.0 - w) * near + w * hardware))


def hardware_scores(rows, width):
    truth = rows["true_delay"]

    def inside(low, high):
        return ((truth >= rows[low] - 0.5 * width) & (truth <= rows[high] + 0.5 * width)).to_numpy()

    return pd.DataFrame({"near": rows["pdf_near"].to_numpy(), "crps": rows["pdf_crps"].to_numpy(),
                         "covered50": inside("pdf_q25", "pdf_q75"), "covered90": inside("pdf_q05", "pdf_q95"),
                         "covered95": inside("pdf_q025", "pdf_q975"), "pit": rows["pdf_pit"].to_numpy(),
                         "std": rows["pdf_std"].to_numpy()})


def pit_distance(pit):
    """Kolmogorov-Smirnov distance of the PIT values from uniform."""
    pit = np.sort(pit[np.isfinite(pit)])
    if len(pit) == 0:
        return np.nan
    i = np.arange(1, len(pit) + 1) / len(pit)
    return max(np.abs(i - pit).max(), np.abs(pit - (i - 1.0 / len(pit))).max())


def summarize(table):
    return {"log score": log_score(table["near"]), "CRPS [ms]": 1e3 * table["crps"].mean(),
            **{f"coverage {c} %": table[f"covered{c}"].mean() for c in (50, 90, 95)},
            "PIT KS": pit_distance(table["pit"].to_numpy()), "std [ms]": 1e3 * table["std"].mean()}


def layers_yaml(model):
    linear = [m for m in model if isinstance(m, torch.nn.Linear)]
    return [{"weights": m.weight.detach().numpy().astype(float).round(7).tolist(),
             "bias": m.bias.detach().numpy().astype(float).round(7).tolist()} for m in linear]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", help="output directory of export_dataset")
    parser.add_argument("--config", default=os.path.join(get_package_share_directory("crawler_estimator_learning"),
                                                         "config", "training.yaml"),
                        help="training config (default: the installed training.yaml)")
    parser.add_argument("--out", help="output directory (default: <dataset>/model)")
    args = parser.parse_args()
    with open(args.config) as file:
        spec = yaml.safe_load(file)
    out = args.out or os.path.join(args.dataset, "model")
    os.makedirs(out, exist_ok=True)
    torch.set_num_threads(os.cpu_count() or 1)

    data = load(args.dataset)
    features = [c for c in data.columns if c.startswith("f_") and c not in spec["exclude"]]
    first, width, count = spec["bins"]["first"], spec["bins"]["width"], spec["bins"]["count"]
    offsets = first + width * np.arange(count)
    model_file = {"type": "learned_delay_residual", "version": 1, "groups": {}}
    report = ["# Learned delay residual", "",
              f"{len(features)} features, {count} bins of {1e3 * width:g} ms from {1e3 * first:g} ms. Test "
              "configurations; log score = -log P(|D - d| <= bin width / 2) (floor 1e-4), lower is better.", ""]
    summary = []
    for group, channels in GROUPS.items():
        rows = data[data["group"] == group]
        train_rows = rows[rows["split"] == "train"]
        train_rows = train_rows.sample(min(len(train_rows), spec["max_train_rows"]), random_state=spec["seed"])
        validation = rows[rows["split"] == "validation"]
        validation = validation.sample(min(len(validation), 200000), random_state=spec["seed"])
        test = rows[rows["split"] == "test"]
        inputs = Inputs(train_rows, features)
        rng = np.random.default_rng(spec["seed"])
        x_val = inputs(validation)
        y_val = soft_labels(validation["dynamic"].to_numpy(), first, width, count)
        model, epochs = [], []
        for k in range(spec.get("ensemble", 1)):
            member_rows = bootstrap(train_rows, rng) if spec.get("ensemble", 1) > 1 else train_rows
            member, history = train(spec, inputs(member_rows),
                                    soft_labels(member_rows["dynamic"].to_numpy(), first, width, count), x_val, y_val,
                                    spec["seed"] + k)
            model.append(member)
            epochs.append(len(history))
        weight = hardware_weight(model, inputs, validation[validation["matched"]], offsets, width)
        print(f"{group}: {len(train_rows)} train rows, {len(model)} members, epochs {epochs}; hardware weight "
              f"{weight}", flush=True)

        truth = test["true_delay"].to_numpy()
        base = test["pdf_mean"].to_numpy()[:, None]
        centers = np.maximum(0.0, base + offsets[None, :])
        marginal = soft_labels(train_rows["dynamic"].to_numpy(), first, width, count).mean(axis=0)
        boosting = HistGradientBoostingRegressor(max_iter=300, learning_rate=0.05, max_leaf_nodes=31,
                                                 l2_regularization=1.0, random_state=0)
        boosting.fit(train_rows[features], train_rows["dynamic"])
        left = train_rows["dynamic"].to_numpy() - boosting.predict(train_rows[features])
        shifted = np.maximum(0.0, base + boosting.predict(test[features])[:, None] + offsets[None, :])
        tables = {
            "hardware": hardware_scores(test, width),
            "marginal": scores(np.repeat(marginal[None, :], len(test), axis=0), centers, truth, width),
            "boosting": scores(np.repeat(soft_labels(left, first, width, count).mean(axis=0)[None, :], len(test),
                                         axis=0), shifted, truth, width),
            "learned": scores(predict(model, inputs(test)), centers, truth, width),
        }
        tables["mixture"] = pd.DataFrame({"near": (1.0 - weight) * tables["learned"]["near"].to_numpy() +
                                          weight * test["pdf_near"].to_numpy()})
        for column in ("crps", "covered50", "covered90", "covered95", "pit", "std"):
            tables["mixture"][column] = np.nan
        load_of = test["bus_load"].to_numpy()
        masks = {"all": np.ones(len(test), bool), "own file": test["matched"].to_numpy(),
                 "other file": ~test["matched"].to_numpy()}
        # The level (another file's calibration error) is the online offset estimation's: by load on own files.
        masks.update({f"own file, {n} load": masks["own file"] & (load_of >= lo) & (load_of < hi)
                      for n, (lo, hi) in LOADS.items()})
        if len(channels) > 1 and group == "enc":
            masks.update({f"own file, {c}": masks["own file"] & (test["channel"] == c).to_numpy() for c in channels})
        for scope, mask in masks.items():
            if not mask.any():
                continue
            for name, table in tables.items():
                summary.append({"group": group, "rows": scope, "test rows": int(mask.sum()), "model": name,
                                **summarize(table[mask])})

        model_file["groups"][group] = {
            "channels": [c for c in channels if c in set(rows["channel"])] or list(channels),
            "bins": {"first": float(first), "width": float(width), "count": int(count)},
            "hardware_weight": float(weight), "inputs": inputs.to_yaml(),
            "members": [layers_yaml(member) for member in model]}

    columns = ["group", "rows", "test rows", "model", "log score", "CRPS [ms]", "coverage 50 %", "coverage 90 %",
               "coverage 95 %", "PIT KS", "std [ms]"]
    report += [markdown(pd.DataFrame(summary), columns), ""]
    with open(os.path.join(out, "report.md"), "w") as file:
        file.write("\n".join(report))
    with open(os.path.join(out, "delay_model.yaml"), "w") as file:
        file.write("# Learned delay residual (train_delay_model.py); delay_model.type learned, model_file.\n")
        yaml.safe_dump(model_file, file, default_flow_style=None, width=1 << 20, sort_keys=False)
    table = pd.DataFrame(summary)
    print(markdown(table[table["rows"].str.startswith("own file")], columns))
    print(f"\nmodel and report: {out}")


if __name__ == "__main__":
    main()
