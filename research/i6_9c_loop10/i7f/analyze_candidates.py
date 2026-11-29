#!/usr/bin/env python3
"""Analyze the deterministic 15D candidates against their known synthetic truth."""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def pct(x):
    x = np.asarray(x)
    return {"p50": float(np.percentile(x, 50)), "p95": float(np.percentile(x, 95)),
            "p99": float(np.percentile(x, 99)), "max": float(np.max(x))}


def main(prefix):
    rows = list(csv.DictReader((prefix.with_suffix(".csv")).open()))
    values = {}
    for mode in "AEFT":
        group = [r for r in rows if r["mode"] == mode]
        values[mode] = {name: np.array([float(r[name]) for r in group])
                        for name in ("tick", "x", "y", "z", "vx", "vy", "vz", "yaw", "nees")}
    truth = values["T"]
    p_truth = np.stack([truth[k] for k in ("x", "y", "z")], axis=1)
    v_truth = np.stack([truth[k] for k in ("vx", "vy", "vz")], axis=1)
    heading = truth["yaw"]
    lateral_unit = np.stack([-np.sin(heading), np.cos(heading)], axis=1)
    true_body_vy = np.sum(v_truth[:, :2] * lateral_unit, axis=1)
    segments = {"straight_1_29": (1, 29), "turn_30_94": (30, 94),
                "brake_and_exit_95_130": (95, 130), "settled_30_130": (30, 130)}
    summary = {"truth_body_lateral_speed_mps": pct(np.abs(true_body_vy)),
               "segments": {}}
    derived = {}
    for mode in "AEF":
        data = values[mode]
        p = np.stack([data[k] for k in ("x", "y", "z")], axis=1)
        v = np.stack([data[k] for k in ("vx", "vy", "vz")], axis=1)
        dp_error = np.diff(p, axis=0) - np.diff(p_truth, axis=0)
        lateral_step_error = np.abs(np.sum(dp_error[:, :2] * lateral_unit[1:], axis=1))
        vel_consistency = np.linalg.norm(np.diff(p, axis=0) / .01 -
                                         .5 * (v[1:] + v[:-1]), axis=1)
        lateral_position_error = np.abs(np.sum((p[:, :2] - p_truth[:, :2]) *
                                               lateral_unit, axis=1))
        velocity_error = np.linalg.norm(v - v_truth, axis=1)
        yaw_error = np.abs(np.arctan2(np.sin(data["yaw"] - heading),
                                      np.cos(data["yaw"] - heading)))
        derived[mode] = lateral_step_error
        for name, (lo, hi) in segments.items():
            ix = np.where((truth["tick"] >= lo) & (truth["tick"] <= hi))[0]
            item = summary["segments"].setdefault(name, {})
            item[mode] = {
                "lateral_step_error_m": pct(lateral_step_error[ix[ix > 0] - 1]),
                "position_velocity_mismatch_mps": pct(vel_consistency[ix[ix > 0] - 1]),
                "lateral_position_error_m": pct(lateral_position_error[ix]),
                "velocity_error_mps": pct(velocity_error[ix]),
                "yaw_error_rad": pct(yaw_error[ix]),
                "nees": pct(data["nees"][ix]),
            }
    corrections = list(csv.DictReader(Path(str(prefix) + "_corrections.csv").open()))
    summary["corrections_after_tick30"] = {}
    for mode in "AEF":
        x = [abs(float(r["lateral_m"])) for r in corrections
             if r["mode"] == mode and int(r["tick"]) >= 30]
        summary["corrections_after_tick30"][mode] = pct(x)

    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    t = truth["tick"] * .01
    for mode, color in (("A", "#555555"), ("E", "#1f77b4"), ("F", "#d95f02")):
        axes[0].plot(t[1:], derived[mode] * 1000, color=color, alpha=.8, label=mode)
        x = [r for r in corrections if r["mode"] == mode]
        axes[1].scatter([int(r["tick"]) * .01 for r in x],
                        [float(r["lateral_m"]) * 1000 for r in x],
                        color=color, s=13, alpha=.7, label=mode)
    axes[0].set_ylabel("Lateral step error vs truth (mm)")
    axes[1].set_ylabel("Immediate lateral correction (mm)")
    axes[1].set_xlabel("Synthetic sensor Header time (s)")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend()
    fig.tight_layout()
    fig.savefig(Path(str(prefix) + "_comparison.png"), dpi=160)
    Path(str(prefix) + "_analysis.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"truth_vy_p95": summary["truth_body_lateral_speed_mps"]["p95"],
                      "settled_lateral_step_error_p95":
                      {m: summary["segments"]["settled_30_130"][m]
                       ["lateral_step_error_m"]["p95"] for m in "AEF"},
                      "settled_correction_p95":
                      {m: summary["corrections_after_tick30"][m]["p95"] for m in "AEF"}},
                     indent=2))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
