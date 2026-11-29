#!/usr/bin/env python3
"""Plot lateral error and response for the controlled 15D input ablation."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).parent
rows = list(csv.DictReader((ROOT / "motion_ablation.csv").open()))
fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
colors = {"raw+vy": "#333333", "fir5+vy": "#1f77b4",
          "raw-no-vy": "#d95f02", "ideal-imu+vy": "#2ca02c"}
for mode, color in colors.items():
    x = [r for r in rows if r["mode"] == mode]
    t = np.array([float(r["time_s"]) for r in x])
    p = np.array([[float(r["x"]), float(r["y"])] for r in x])
    truth = np.array([[float(r["truth_x"]), float(r["truth_y"])] for r in x])
    yaw = np.array([float(r["truth_yaw"]) for r in x])
    lateral = np.stack([-np.sin(yaw), np.cos(yaw)], axis=1)
    error = np.sum((p - truth) * lateral, axis=1)
    step_error = np.sum((np.diff(p, axis=0) - np.diff(truth, axis=0)) * lateral[1:], axis=1)
    axes[0].plot(t, error * 1000, color=color, label=mode, linewidth=1)
    axes[1].plot(t[1:], step_error * 1000, color=color, label=mode, linewidth=.8)
axes[0].set_ylabel("Lateral position error (mm)")
axes[1].set_ylabel("Lateral step error (mm / 5 ms)")
axes[1].set_xlabel("Synthetic Header time (s)")
for ax in axes:
    ax.set_xlim(1.0, 3.0)
    ax.grid(alpha=.25)
    ax.legend(ncol=2)
fig.tight_layout()
fig.savefig(ROOT / "motion_ablation.png", dpi=160)
