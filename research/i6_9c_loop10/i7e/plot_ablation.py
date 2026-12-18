#!/usr/bin/env python3
"""Render the two fixed-input EKF ablation windows from saved CSV/JSON."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


WINDOWS = ("ablation_925_945", "ablation_1125_1145")
LABELS = ("925–945 s", "1125–1145 s")
SOURCES = ("steps1", "steps5", "recorded")
COLORS = ("#dc605a", "#397eb5", "#2a9d73")


def load_csv(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    return {key: np.array([float(row[key]) for row in rows])
            for key in ("bag_time_s", "x", "y", "yaw", "vx", "wz")}


def lateral_steps(data):
    movement = np.column_stack((np.diff(data["x"]), np.diff(data["y"])))
    heading = data["yaw"][:-1]
    lateral = np.column_stack((-np.sin(heading), np.cos(heading)))
    return 1000 * np.abs(np.sum(movement * lateral, axis=1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-dir', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), constrained_layout=True)
    x = np.arange(2)
    width = 0.22
    for i, (source, color) in enumerate(zip(SOURCES, COLORS)):
        values = []
        for window in WINDOWS:
            summary = json.loads((args.input_dir / window / "summary.json").read_text())
            values.append(summary["metrics"][source]["lateral_step_mm"]["p95"])
        axes[0].bar(x + (i - 1) * width, values, width, label=source, color=color)
    axes[0].set_xticks(x, LABELS)
    axes[0].set_ylabel("Lateral 10 ms step P95 (mm)")
    axes[0].set_title("Same recorded NDT and Twist input: old 6D EKF steps=1/5")
    axes[0].grid(axis="y", alpha=0.25)
    axes[0].legend()

    for source, color in zip(SOURCES, COLORS):
        data = load_csv(args.input_dir / WINDOWS[0] / f"{source}.csv")
        t = data["bag_time_s"][1:]
        mask = (t >= 932) & (t < 934)
        axes[1].plot(t[mask], lateral_steps(data)[mask], label=source,
                     color=color, linewidth=1.0, alpha=0.85)
    axes[1].set_xlabel("Loop10 bag time (s)")
    axes[1].set_ylabel("Absolute lateral step (mm)")
    axes[1].set_title("Representative 2 s sample; the bar chart uses full 20 s windows")
    axes[1].grid(alpha=0.25)
    axes[1].legend()
    with args.out.open("xb") as output:
        fig.savefig(output, format="png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
