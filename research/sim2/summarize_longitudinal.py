#!/usr/bin/env python3
"""Summarize SIM-2 longitudinal_output.csv using its recorded GT condition labels."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np


def stats(values):
    x = np.asarray(values, dtype=float)
    return {
        "n": int(x.size),
        "mean": float(np.mean(x)),
        "median": float(np.median(x)),
        "rmse": float(np.sqrt(np.mean(x * x))),
        "signed_p95": float(np.percentile(x, 95)),
        "signed_p99": float(np.percentile(x, 99)),
        "abs_p50": float(np.percentile(np.abs(x), 50)),
        "abs_p95": float(np.percentile(np.abs(x), 95)),
        "abs_p99": float(np.percentile(np.abs(x), 99)),
        "abs_max": float(np.max(np.abs(x))),
        "positive_pct": float(np.mean(x > 0) * 100),
        "negative_pct": float(np.mean(x < 0) * 100),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path, help="longitudinal_output.csv")
    parser.add_argument("output", type=Path, help="summary JSON")
    args = parser.parse_args()
    grouped = defaultdict(list)
    with args.input.open(newline="") as stream:
        for row in csv.DictReader(stream):
            grouped[row["group"]].append(row)

    summary = {
        "sign": "positive means estimated base_link ahead of GT along GT travel direction",
        "official_time_shift_applied": False,
        "groups": {},
    }
    for name, rows in grouped.items():
        get = lambda key: np.asarray([float(row[key]) for row in rows])
        error = get("signed_longitudinal_m")
        speed = get("gt_speed_mps")
        accel = get("gt_longitudinal_accel_mps2")
        curvature = get("curvature_inv_m")
        track_s = get("track_s_m")
        time_s = get("header_s")
        masks = {
            "all": np.ones(error.size, dtype=bool),
            "static": speed < 0.5,
            "cruise": (speed >= 0.5) & (np.abs(accel) <= 0.4),
            "accel": (speed >= 0.5) & (accel > 0.4),
            "brake": (speed >= 0.5) & (accel < -0.4),
            "straight": curvature < 0.005,
            "bend": curvature >= 0.005,
            "high_speed_bend": (speed >= 25.0) & (curvature >= 0.005),
        }
        slope, intercept = np.polyfit(speed, error, 1)
        fitted = slope * speed + intercept
        correlation = lambda x: float(np.corrcoef(x, error)[0, 1])
        summary["groups"][name] = {
            "signed_longitudinal_m": stats(error),
            "by_condition": {
                key: stats(error[mask]) for key, mask in masks.items()
            },
            "diagnostic_fit_error_vs_speed": {
                "slope_m_per_mps": float(slope),
                "equivalent_ms_if_only_phase": float(-1000 * slope),
                "intercept_m": float(intercept),
                "r2": float(1 - np.sum((error - fitted) ** 2)
                            / np.sum((error - np.mean(error)) ** 2)),
                "corr_speed": correlation(speed),
                "corr_accel": correlation(accel),
                "corr_track_s": correlation(track_s),
                "corr_time": correlation(time_s),
            },
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    main()
