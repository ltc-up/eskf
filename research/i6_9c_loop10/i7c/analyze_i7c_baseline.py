#!/usr/bin/env python3
"""Rebuild the I7-C existing-data baseline plot without copying the capture."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def original_lateral_p95(path: Path, lo: float, hi: float) -> float:
    rows = []
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            t = float(row["header_time_s"])
            if lo <= t <= hi:
                rows.append([t, float(row["x"]), float(row["y"]),
                             float(row["yaw"]), float(row["vx"] or 0.0)])
    a = np.asarray(rows)
    dt = np.diff(a[:, 0])
    dp = np.diff(a[:, 1:3], axis=0)
    dyaw = (np.diff(a[:, 3]) + np.pi) % (2 * np.pi) - np.pi
    yaw_mid = a[:-1, 3] + 0.5 * dyaw
    lateral = -dp[:, 0] * np.sin(yaw_mid) + dp[:, 1] * np.cos(yaw_mid)
    speed = 0.5 * (a[:-1, 4] + a[1:, 4])
    valid = (dt > 0.0) & (dt <= 0.03) & (speed >= 10.0)
    return float(np.percentile(np.abs(lateral[valid]), 95) * 1000.0)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=Path, required=True,
                        help="existing I7-B run directory")
    parser.add_argument("--out", type=Path, required=True,
                        help="I7-C report output directory")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    summary = json.loads((args.run / "analysis/summary_i7b.json").read_text())
    old_ekf = args.run / "analysis/original_ekf_target.csv"
    windows = (("925–945 s", "925_945", 925.0, 945.0),
               ("1125–1145 s", "1125_1145", 1125.0, 1145.0))
    series = ("Original EKF", "A100", "B0", "C20", "C50")
    values = {name: [] for name in series}
    for _, key, lo, hi in windows:
        values["Original EKF"].append(original_lateral_p95(old_ekf, lo, hi))
        for name in ("A_100Hz", "B0", "C20", "C50"):
            target = summary["target_window_metrics"][name][key]
            values[name.replace("A_100Hz", "A100")].append(
                1000.0 * target["lateral_step_abs_m_10ms"]["p95"])

    csv_path = args.out / "i7c_existing_lateral_p95.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["window", *series])
        for i, (label, *_rest) in enumerate(windows):
            writer.writerow([label, *[values[name][i] for name in series]])

    fig, ax = plt.subplots(figsize=(10.5, 5.4), constrained_layout=True)
    x = np.arange(len(windows))
    width = 0.13
    colors = ["#222222", "#7f8c8d", "#2980b9", "#27ae60", "#16a085"]
    for i, (name, color) in enumerate(zip(series, colors)):
        vals = np.asarray(values[name], dtype=float)
        mask = np.isfinite(vals)
        ax.bar(x[mask] + (i - 2.5) * width, vals[mask], width,
               label=name, color=color)
    ax.set_xticks(x, [w[0] for w in windows])
    ax.set_ylabel("Absolute lateral step P95 (mm / 10 ms)")
    ax.set_title("I7-C stable high-speed windows — D capture unavailable")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(ncol=5, frameon=False, loc="upper center", bbox_to_anchor=(0.5, 1.02))
    fig.savefig(args.out / "i7c_existing_lateral_p95.png", dpi=170, bbox_inches="tight")


if __name__ == "__main__":
    main()
