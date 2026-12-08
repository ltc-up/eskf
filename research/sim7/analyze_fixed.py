#!/usr/bin/env python3
"""Score SIM-7 fixed-observation recovery experiments on the SIM-1 GT grid."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim6b"))
import sim6b_common as C


def wrap(x):
    return np.remainder(x + np.pi, 2. * np.pi) - np.pi


def load_events(run):
    with (run / "event_trace.csv").open() as stream:
        return list(csv.DictReader(stream))


def summarize(values):
    x = np.asarray(values, dtype=float)
    return {"n": int(x.size), "rmse": float(np.sqrt(np.mean(x*x))),
            "p95_abs": float(np.percentile(np.abs(x), 95)),
            "p99_abs": float(np.percentile(np.abs(x), 99)),
            "max_abs": float(np.max(np.abs(x)))} if x.size else None


def trajectory_errors(gt, trajectory, grid):
    t, p, q = trajectory
    est_p = np.column_stack([np.interp(grid, t, p[:, i]) for i in range(3)])
    est_q = Slerp(t, q)(grid)
    gt_p = np.column_stack([np.interp(grid, gt["t"], gt["p"][:, i]) for i in range(3)])
    gt_q = Slerp(gt["t"], gt["q"])(grid)
    gt_v = np.column_stack([np.interp(grid, gt["t"], gt["v"][:, i]) for i in range(3)])
    tangent = gt_v[:, :2] / np.maximum(np.linalg.norm(gt_v[:, :2], axis=1)[:, None], 1e-9)
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    delta = est_p - gt_p
    yaw = wrap((est_q * gt_q.inv()).as_euler("xyz")[:, 2])
    return {"along": np.sum(delta[:, :2] * tangent, axis=1),
            "cross": np.sum(delta[:, :2] * normal, axis=1),
            "xy": np.linalg.norm(delta[:, :2], axis=1),
            "yaw_deg": np.degrees(yaw)}


def phase_metrics(err, grid, origin, start, end):
    windows = {
        "pre_10s": (grid >= origin + start - 10.) & (grid < origin + start),
        "injected": (grid >= origin + start) & (grid < origin + end),
        "recovery_5s": (grid >= origin + end) & (grid < origin + end + 5.),
        "post_5_20s": (grid >= origin + end + 5.) & (grid < origin + end + 20.),
        "all": np.ones(grid.shape, dtype=bool),
    }
    return {name: {axis: summarize(err[axis][mask]) for axis in err}
            for name, mask in windows.items()}


def trace_summary(events, origin_ns, start, end):
    lidar = [r for r in events if r["source"] == "LIDAR"]
    origin = origin_ns * 1e-9
    def rel(r):
        return (int(r["event_stamp_ns"]) - origin_ns) * 1e-9
    inside = [r for r in lidar if start <= rel(r) < end]
    restored = [r for r in lidar if rel(r) >= end]
    reasons = {}
    for row in inside:
        reason = row["measurement_reason"] or row["reason"]
        reasons[reason] = reasons.get(reason, 0) + 1
    # Event insertion can succeed while the final LiDAR measurement is
    # rejected. DelayedReplay may also revise earlier decisions, so report
    # the final measurement outcome rather than submission status.
    first_accept = next((r for r in restored if r["measurement_fused"] == "1" and
                         r["measurement_reason"] == "ACCEPT"), None)
    first_reason = restored[0] if restored else None
    return {
        "origin_lidar_header_ns": origin_ns,
        "injected_lidar_count": len(inside),
        "injected_decision_reasons": reasons,
        "post_window_first_reason": (first_reason["measurement_reason"] or first_reason["reason"])
        if first_reason else None,
        "first_post_window_accept_s": (rel(first_accept)-end) if first_accept else None,
        "post_window_lidar_count": len(restored),
        "post_window_rejected": sum(r["measurement_fused"] != "1" for r in restored),
        "post_window_reasons": {
            reason: sum((r["measurement_reason"] or r["reason"]) == reason for r in restored)
            for reason in sorted({r["measurement_reason"] or r["reason"] for r in restored})},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--baseline", type=Path, required=True)
    ap.add_argument("--start-s", type=float, required=True)
    ap.add_argument("--end-s", type=float, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not (a.run / "COMPLETE").is_file() or not (a.baseline / "COMPLETE").is_file():
        raise SystemExit("both run and baseline must be complete")
    gt = C.load_gt()
    t, p, q = C.load_state(a.run / "ros_outputs")
    tb, pb, qb = C.load_state(a.baseline / "ros_outputs")
    grid = gt["t"][(gt["t"] >= max(t[0], tb[0])) & (gt["t"] <= min(t[-1], tb[-1]))]
    if grid.size == 0:
        raise SystemExit("run and baseline have no common GT timestamps")
    err = trajectory_errors(gt, (t, p, q), grid)
    base = trajectory_errors(gt, (tb, pb, qb), grid)
    events = load_events(a.run)
    lidar = [r for r in events if r["source"] == "LIDAR"]
    if not lidar:
        raise SystemExit("no LIDAR event trace")
    origin_ns = int(lidar[0]["event_stamp_ns"])
    report = {
        "run": str(a.run), "baseline": str(a.baseline),
        "window_s_from_first_lidar_header": [a.start_s, a.end_s],
        "grid_samples": int(grid.size),
        "absolute_metrics": phase_metrics(err, grid, origin_ns*1e-9, a.start_s, a.end_s),
        "baseline_metrics": phase_metrics(base, grid, origin_ns*1e-9, a.start_s, a.end_s),
        "trace": trace_summary(events, origin_ns, a.start_s, a.end_s),
    }
    report["same_grid_delta"] = {
        phase: {axis: summarize(np.asarray(err[axis])[mask] - np.asarray(base[axis])[mask])
                for axis in err}
        for phase, mask in {
            "injected": (grid >= origin_ns*1e-9+a.start_s) & (grid < origin_ns*1e-9+a.end_s),
            "recovery_5s": (grid >= origin_ns*1e-9+a.end_s) &
                           (grid < origin_ns*1e-9+a.end_s+5.),
            "post_5_20s": (grid >= origin_ns*1e-9+a.end_s+5.) &
                           (grid < origin_ns*1e-9+a.end_s+20.),
        }.items()}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(report, indent=2))
    print(json.dumps({"run": a.run.name, "window": report["trace"],
                      "absolute": report["absolute_metrics"],
                      "delta": report["same_grid_delta"]}, indent=2))


if __name__ == "__main__":
    main()
