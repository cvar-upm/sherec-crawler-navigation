# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Is the delay residual of the hardware timing model learnable from the online timing features?

  ros2 run crawler_estimator_learning analyze_dataset delay_dataset

Per sensor group (imu, incl, enc) and target:
  residual  true delay - mean of the hardware model's PDF (calibration error + time-varying part)
  dynamic   residual - its median over the run and channel (the time-varying part alone)
it writes <dataset>/analysis/:
  report.md       residual statistics; per feature: Spearman and Pearson correlation and mutual information;
                  a gradient-boosting regressor trained on the train configurations, scored on the test
                  configurations against predicting zero, i.e. the hardware model alone (skill = 1 - MSE / MSE of zero,
                  RMSE, MAE, R^2 against the mean); permutation importance
  correlation_<target>.png   |Spearman| per feature and group
  bins_<group>_<target>.png  residual median and 25-75 % band over deciles of the strongest features
  fit_<group>_<target>.png   predicted against true on the test configurations
"""

import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from sklearn.ensemble import HistGradientBoostingRegressor  # noqa: E402
from sklearn.feature_selection import mutual_info_regression  # noqa: E402
from sklearn.inspection import permutation_importance  # noqa: E402

GROUPS = {"imu": ("gyro", "accel"), "incl": ("inclinometer", "inclinometer_accel"),
          "enc": ("motor_encoder_l", "motor_encoder_r")}
TARGETS = ("residual", "dynamic")
# Features of the configuration (hardware prior): they can identify a training configuration.
PRIOR = ("f_prior_median", "f_prior_std", "f_pred_mean", "f_pred_std")
# Long windows (seconds): the timing regime.
LONG = ("f_excess_mean_2s", "f_excess_std_2s", "f_excess_mean_10s", "f_excess_std_10s", "f_spread_mean_10s",
        "f_locked_fraction_10s", "f_rate_2s", "f_rate_10s", "f_all_excess_std_2s", "f_all_excess_std_10s",
        "f_sequence_rate_10s", "f_burst_fraction_10s", "f_gap_1ms_fraction_10s", "f_gap_2ms_fraction_10s",
        "f_gap_mean_10s")
MAX_ROWS = 20000  # per group for mutual information and permutation importance
MAX_TRAIN = 300000  # training rows per fit
LOADS = {"low": (0.0, 0.1), "mid": (0.1, 0.3), "high": (0.3, np.inf)}  # background share of the bus


def load(directory):
    path = os.path.join(directory, "dataset.parquet")
    data = pd.read_parquet(path) if os.path.exists(path) else pd.read_csv(os.path.join(directory, "dataset.csv.gz"))
    data["group"] = data["channel"].map({c: g for g, cs in GROUPS.items() for c in cs})
    run_median = data.groupby(["config", "run", "channel"])["residual"].transform("median")
    data["dynamic"] = data["residual"] - run_median
    # Applied as new, but a late repeat of an earlier sample: an identity error, not a delay.
    data["identity_error"] = data["new_sample"] == 0
    return data


def correlations(rows, features, target, rng):
    table = []
    sample = rows.sample(min(len(rows), MAX_ROWS), random_state=int(rng.integers(1 << 31)))
    for feature in features:
        valid = rows[[feature, target]].dropna()
        if len(valid) < 50 or valid[feature].nunique() < 2:
            continue
        spearman = valid[feature].corr(valid[target], method="spearman")
        pearson = valid[feature].corr(valid[target])
        s = sample[[feature, target]].dropna()
        mi = mutual_info_regression(s[[feature]].to_numpy(), s[target].to_numpy(), random_state=0)[0] \
            if len(s) > 50 and s[feature].nunique() > 1 else np.nan
        table.append({"feature": feature, "spearman": spearman, "pearson": pearson, "mutual_information": mi,
                      "valid": len(valid) / len(rows)})
    return pd.DataFrame(table).sort_values("spearman", key=lambda s: -s.abs()).reset_index(drop=True)


def learnability(rows, features, target, importance=True):
    train = rows[rows["split"] == "train"]
    test = rows[rows["split"] == "test"]
    if test.empty:
        test = rows[rows["split"] == "validation"]
    if train.empty or test.empty:
        return None
    train = train.sample(min(len(train), MAX_TRAIN), random_state=0)
    model = HistGradientBoostingRegressor(max_iter=300, learning_rate=0.05, max_leaf_nodes=31,
                                          l2_regularization=1.0, random_state=0)
    model.fit(train[features], train[target])
    predicted = model.predict(test[features])
    truth = test[target].to_numpy()
    left = truth - predicted
    result = {
        "train_rows": len(train), "test_rows": len(test),
        "rmse_zero_ms": 1e3 * np.sqrt((truth ** 2).mean()), "rmse_ms": 1e3 * np.sqrt((left ** 2).mean()),
        "mae_zero_ms": 1e3 * np.abs(truth).mean(), "mae_ms": 1e3 * np.abs(left).mean(),
        "skill": 1.0 - (left ** 2).mean() / (truth ** 2).mean(),
        "r2": 1.0 - (left ** 2).mean() / ((truth - truth.mean()) ** 2).mean(),
        "predicted": predicted, "truth": truth,
    }
    # By the timing file of the run (own or another configuration's).
    for matched, name in ((True, "own"), (False, "other")):
        mask = (test["matched"] == matched).to_numpy()
        result[f"skill_{name}"] = 1.0 - (left[mask] ** 2).mean() / (truth[mask] ** 2).mean() if mask.any() else np.nan
    # By the background load of the bus.
    load = test["bus_load"].to_numpy() if "bus_load" in test else np.full(len(test), np.nan)
    for name, (low, high) in LOADS.items():
        mask = (load >= low) & (load < high)
        result[f"skill_{name}"] = 1.0 - (left[mask] ** 2).mean() / (truth[mask] ** 2).mean() if mask.any() else np.nan
        result[f"rmse_zero_{name}_ms"] = 1e3 * np.sqrt((truth[mask] ** 2).mean()) if mask.any() else np.nan
    if not importance:
        return result
    sample = test.sample(min(len(test), MAX_ROWS), random_state=0)
    importance = permutation_importance(model, sample[features], sample[target], n_repeats=3, random_state=0)
    result["importance"] = pd.Series(importance.importances_mean, index=features).sort_values(ascending=False)
    return result


def plot_correlations(tables, target, path):
    features = sorted({f for t in tables.values() for f in t["feature"]})
    figure, axis = plt.subplots(figsize=(10, 0.28 * len(features) + 1.5))
    height = 0.8 / len(tables)
    for i, (group, table) in enumerate(tables.items()):
        values = table.set_index("feature")["spearman"].reindex(features).abs().to_numpy()
        axis.barh(np.arange(len(features)) + i * height, values, height=height, label=group)
    axis.set_yticks(np.arange(len(features)) + 0.4 - height / 2)
    axis.set_yticklabels([f[2:] for f in features], fontsize=8)
    axis.set_xlabel(f"|Spearman| with {target}")
    axis.legend()
    axis.grid(axis="x", alpha=0.3)
    figure.tight_layout()
    figure.savefig(path, dpi=90)
    plt.close(figure)


def plot_bins(rows, table, target, title, path, count=6):
    top = table["feature"].head(count).tolist()
    figure, axes = plt.subplots(2, 3, figsize=(13, 7))
    for axis, feature in zip(axes.flat, top):
        valid = rows[[feature, target]].dropna()
        try:
            bins = pd.qcut(valid[feature], 10, duplicates="drop")
        except ValueError:
            continue
        grouped = valid.groupby(bins, observed=True)
        centre = grouped[feature].median().to_numpy()
        axis.fill_between(centre, 1e3 * grouped[target].quantile(0.25).to_numpy(),
                          1e3 * grouped[target].quantile(0.75).to_numpy(), alpha=0.3)
        axis.plot(centre, 1e3 * grouped[target].median().to_numpy(), "o-")
        axis.set_xlabel(feature[2:])
        axis.set_ylabel(f"{target} [ms]")
        axis.grid(alpha=0.3)
    figure.suptitle(title)
    figure.tight_layout()
    figure.savefig(path, dpi=90)
    plt.close(figure)


def plot_fit(result, title, path):
    figure, axis = plt.subplots(figsize=(5.5, 5))
    axis.hexbin(1e3 * result["truth"], 1e3 * result["predicted"], gridsize=60, bins="log", mincnt=1)
    limits = np.percentile(1e3 * result["truth"], [0.5, 99.5])
    axis.plot(limits, limits, "r-", lw=1)
    axis.set_xlim(limits)
    axis.set_ylim(limits)
    axis.set_xlabel("true [ms]")
    axis.set_ylabel("predicted [ms]")
    axis.set_title(f"{title}: skill {result['skill']:.2f}")
    figure.tight_layout()
    figure.savefig(path, dpi=90)
    plt.close(figure)


def markdown(table, columns, digits=3):
    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for _, row in table.iterrows():
        lines.append("| " + " | ".join(f"{row[c]:.{digits}f}" if isinstance(row[c], float) else str(row[c])
                                       for c in columns) + " |")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", help="output directory of export_dataset")
    args = parser.parse_args()

    data = load(args.dataset)
    out = os.path.join(args.dataset, "analysis")
    os.makedirs(out, exist_ok=True)
    features = [c for c in data.columns if c.startswith("f_")]
    rng = np.random.default_rng(0)

    report = ["# Delay residual: learnable signal", "",
              f"{len(data)} rows, {data['config'].nunique()} timing configurations "
              f"({', '.join(f'{k} {v}' for k, v in data.groupby('split')['config'].nunique().items())}), "
              f"{len(features)} online features. residual = true delay - hardware PDF mean; "
              "dynamic = residual - its median over the run and channel.", "",
              "## Residual left by the hardware timing model [ms]", ""]
    stats = []
    for group in GROUPS:
        for matched in (True, False):
            rows = data[(data["group"] == group) & (data["matched"] == matched)]
            if rows.empty:
                continue
            stats.append({"group": group, "timing file": "own" if matched else "other", "rows": len(rows),
                          "residual mean": 1e3 * rows["residual"].mean(), "residual std": 1e3 * rows["residual"].std(),
                          "residual MAE": 1e3 * rows["residual"].abs().mean(),
                          "dynamic std": 1e3 * rows["dynamic"].std()})
    report += [markdown(pd.DataFrame(stats), ["group", "timing file", "rows", "residual mean", "residual std",
                                              "residual MAE", "dynamic std"], 2), ""]
    errors = data.groupby("group").agg(rows=("identity_error", "size"), errors=("identity_error", "sum"))
    errors["share %"] = 100.0 * errors["errors"] / errors["rows"]
    errors["residual std, errors [ms]"] = 1e3 * data[data["identity_error"]].groupby("group")["residual"].std()
    errors["residual std, others [ms]"] = 1e3 * data[~data["identity_error"]].groupby("group")["residual"].std()
    report += ["Identity errors (applied as new, but a late repeat of an earlier sample):", "",
               markdown(errors.reset_index(), ["group", "rows", "errors", "share %", "residual std, errors [ms]",
                                               "residual std, others [ms]"], 2), ""]

    summary = []
    scopes = [("all applied", data)]
    if data["identity_error"].any():
        scopes.append(("identity correct", data[~data["identity_error"]]))
    for scope, scoped in scopes:
        for target in TARGETS:
            tables = {}
            report += [f"## Target: {target} ({scope} rows)", ""]
            for group in GROUPS:
                rows = scoped[scoped["group"] == group]
                table = correlations(rows, features, target, rng)
                tables[group] = table
                report += [f"### {group}: strongest features", "",
                           markdown(table.head(10), ["feature", "spearman", "pearson", "mutual_information", "valid"]), ""]
                plot_bins(rows, table, target, f"{group}: {target} against its strongest features",
                          os.path.join(out, f"bins_{group}_{target}_{scope.split()[0]}.png"))
                result = learnability(rows, features, target)
                if result is None:
                    continue
                timing_only = learnability(rows, [f for f in features if f not in PRIOR], target, False)
                short = learnability(rows, [f for f in features if f not in LONG], target, False)
                plot_fit(result, f"{group} {target}", os.path.join(out, f"fit_{group}_{target}_{scope.split()[0]}.png"))
                summary.append({"rows": scope, "target": target, "group": group, "test rows": result["test_rows"],
                                "RMSE zero [ms]": result["rmse_zero_ms"], "RMSE [ms]": result["rmse_ms"],
                                "MAE zero [ms]": result["mae_zero_ms"], "MAE [ms]": result["mae_ms"],
                                "skill short": short["skill"], "skill": result["skill"],
                                "skill own file": result["skill_own"], "skill other file": result["skill_other"],
                                "skill without prior": timing_only["skill"],
                                **{f"RMSE zero {n} load [ms]": result[f"rmse_zero_{n}_ms"] for n in LOADS},
                                **{f"skill {n} load": result[f"skill_{n}"] for n in LOADS}})
                report += [f"Gradient boosting on the test configurations: skill {result['skill']:.3f} (R^2 "
                           f"{result['r2']:.3f}), RMSE {result['rmse_zero_ms']:.2f} -> {result['rmse_ms']:.2f} ms, MAE "
                           f"{result['mae_zero_ms']:.2f} -> {result['mae_ms']:.2f} ms. Permutation importance: "
                           + ", ".join(f"{k[2:]} {v:.3g}" for k, v in result["importance"].head(6).items()), ""]
            plot_correlations(tables, target, os.path.join(out, f"correlation_{target}_{scope.split()[0]}.png"))

    report += ["## Learnability summary (test configurations)", "",
               markdown(pd.DataFrame(summary), ["rows", "target", "group", "test rows", "RMSE zero [ms]", "RMSE [ms]",
                                                "MAE zero [ms]", "MAE [ms]", "skill short", "skill", "skill own file",
                                                "skill other file", "skill without prior"]), "",
               "By the background load of the bus (low < 0.1 <= mid < 0.3 <= high):", "",
               markdown(pd.DataFrame(summary), ["rows", "target", "group"] +
                        [f"RMSE zero {n} load [ms]" for n in LOADS] + [f"skill {n} load" for n in LOADS]),
               "", "skill = 1 - MSE / MSE of predicting zero (the hardware model alone), all features; short: without "
               "the long windows (seconds); own / other file: runs with their own or another configuration's timing "
               "file; without prior: the features of the configuration (" + ", ".join(p[2:] for p in PRIOR) +
               ") left out.", ""]
    with open(os.path.join(out, "report.md"), "w") as file:
        file.write("\n".join(report))
    print("\n".join(report[-(2 * len(summary) + 9):]))
    print(f"\nreport and figures: {out}")


if __name__ == "__main__":
    main()
