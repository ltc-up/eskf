#!/usr/bin/env python3
"""Summarize a full-run I7-G capture and replayed 100 Hz A/F trajectories."""
import csv
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np


class ConverterVelocityFilter:
    """Historical ekf_converter/include/velocity_sensor_filter.hpp translation."""
    def __init__(self):
        self.initialized = False
        self.last_t = 0.0
        self.x = np.zeros(3)
        self.p = np.eye(3)

    def push(self, t, z):
        if not self.initialized or t - self.last_t > 1.0:
            self.initialized = True
            self.last_t = t
            self.x = np.array([z, 0.0, 0.0])
            self.p = np.eye(3)
            return float(z)
        dt = t - self.last_t
        a = np.array([[1.0, dt, 0.5 * dt * dt],
                      [0.0, 1.0, dt], [0.0, 0.0, 1.0]])
        q = np.array([[dt**5 / 20.0, dt**4 / 8.0, dt**3 / 6.0],
                      [dt**4 / 8.0, dt**3 / 3.0, dt**2 / 2.0],
                      [dt**3 / 6.0, dt**2 / 2.0, dt]])
        self.x = a @ self.x
        self.p = a @ self.p @ a.T + q
        k = self.p[:, 0] / (self.p[0, 0] + 0.01**2)
        self.x += k * (z - self.x[0])
        self.p = (np.eye(3) - np.outer(k, [1.0, 0.0, 0.0])) @ self.p
        self.last_t = t
        return float(self.x[0])


def percentiles(values):
    values = np.asarray(values, dtype=float)
    if not values.size:
        return [float("nan")] * 4
    return [float(np.percentile(values, q)) for q in (50, 95, 99, 100)]


def write_dicts(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def summarize_capture(root, outdir):
    event_counts, accepted, fused = Counter(), Counter(), Counter()
    event_ages = {"KISTLER": [], "WHEEL": [], "LIDAR": [], "IMU": []}
    kistler = []
    start, end = {}, {}
    with (root / "full_event_trace.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            src = r["source"]
            stamp, frontier = int(r["event_stamp_ns"]), int(r["frontier_after_ns"])
            event_counts[src] += 1
            accepted[src] += r["accepted"] == "1"
            fused[src] += r["fused"] == "1"
            event_ages[src].append((frontier - stamp) / 1e6)
            start[src] = min(start.get(src, stamp), stamp)
            end[src] = max(end.get(src, stamp), stamp)
            if src == "KISTLER":
                kistler.append((stamp, int(r["event_id"]), float(r["payload0"]),
                                float(r["payload1"]), float(r["payload3"]) > .5,
                                float(r["payload4"]) > .5, float(r["payload5"]) > .5))

    checkpoints = []
    with (root / "checkpoints.csv").open(newline="") as f:
        checkpoints = [r for r in csv.DictReader(f) if int(r["stamp_ns"]) > 0]
    state_counts = Counter(r["tracking_state"] for r in checkpoints)
    source_counts = Counter(r["imu_source"] for r in checkpoints)
    active_counts = Counter(r["publication_active"] for r in checkpoints)
    state_rows = [{"metric": "state_" + k, "value": v} for k, v in sorted(state_counts.items())]
    state_rows += [{"metric": "imu_source_enum_" + k, "value": v}
                   for k, v in sorted(source_counts.items())]
    state_rows += [{"metric": "publication_active_" + k, "value": v}
                   for k, v in sorted(active_counts.items())]
    state_rows += [
        {"metric": "valid_checkpoints", "value": len(checkpoints)},
        {"metric": "max_pending_observations", "value": max(
            (int(r["pending_observations"]) for r in checkpoints), default=0)},
        {"metric": "final_state", "value": checkpoints[-1]["tracking_state"]},
        {"metric": "final_stamp_ns", "value": checkpoints[-1]["stamp_ns"]},
    ]
    write_dicts(outdir / "capture_health_summary.csv", state_rows)

    rows = []
    for src in sorted(event_counts):
        age = percentiles(event_ages[src])
        rows.append({"source": src, "events": event_counts[src],
                     "replay_accepted": accepted[src], "fused": fused[src],
                     "duration_s": (end[src] - start[src]) / 1e9,
                     "age_p50_ms": age[0], "age_p95_ms": age[1],
                     "age_p99_ms": age[2], "age_max_ms": age[3]})
    write_dicts(outdir / "capture_event_summary.csv", rows)

    # Replay Converter's original three-state filter on the accepted raw Kistler
    # sequence. This reports preprocessing effects only; it is not fused back
    # into ESKF because successive filtered outputs are correlated.
    kistler.sort()
    filters = [ConverterVelocityFilter(), ConverterVelocityFilter()]
    raw, conv, use_x, use_y, status_good = [[], []], [[], []], 0, 0, 0
    for stamp, _, vx, vy, good, ux, uy in kistler:
        if not good:
            continue
        status_good += 1
        use_x += ux
        use_y += uy
        t = stamp * 1e-9
        raw[0].append(vx); raw[1].append(vy)
        conv[0].append(filters[0].push(t, vx))
        conv[1].append(filters[1].push(t, vy))
    conv_rows = []
    for i, axis in enumerate(("vx", "vy")):
        raw_a, conv_a = np.asarray(raw[i]), np.asarray(conv[i])
        conv_rows.append({"axis": axis, "samples": len(raw_a),
                          "raw_step_p95_mps": percentiles(np.abs(np.diff(raw_a)))[1],
                          "converter_step_p95_mps": percentiles(np.abs(np.diff(conv_a)))[1],
                          "raw_step_max_mps": percentiles(np.abs(np.diff(raw_a)))[3],
                          "converter_step_max_mps": percentiles(np.abs(np.diff(conv_a)))[3],
                          "abs_raw_filter_error_p95_mps": percentiles(np.abs(raw_a-conv_a))[1],
                          "abs_raw_filter_error_max_mps": percentiles(np.abs(raw_a-conv_a))[3],
                          "use_x_samples": use_x, "use_y_samples": use_y,
                          "status_good_samples": status_good})
    write_dicts(outdir / "converter_velocity_summary.csv", conv_rows)

    trajectory = root / "f2_f3_f5_trajectory_100hz.csv"
    by_mode = {m: [] for m in ("A", "F2", "F3", "F5")}
    with trajectory.open(newline="") as f:
        for r in csv.DictReader(f):
            by_mode[r["mode"]].append(r)
    traj_rows = []
    for mode, rr in by_mode.items():
        rr.sort(key=lambda r: int(r["stamp_ns"]))
        ap = np.array([[float(r["A_px"]), float(r["A_py"])] for r in rr])
        fp = np.array([[float(r["F_px"]), float(r["F_py"])] for r in rr])
        av = np.array([[float(r["A_vx"]), float(r["A_vy"])] for r in rr])
        yaw = np.unwrap(np.array([float(r["A_yaw"]) for r in rr]))
        da, df = np.diff(ap, axis=0), np.diff(fp, axis=0)
        yaw_rate = np.diff(yaw) / .01
        lat = np.array([-np.sin(yaw[1:]), np.cos(yaw[1:])]).T
        lat_a = np.abs(np.sum(lat * da, axis=1))
        lat_f = np.abs(np.sum(lat * df, axis=1))
        speed = np.linalg.norm(av[1:], axis=1)
        straight = (speed > 10.0) & (np.abs(yaw_rate) < .03)
        turn = (speed > 10.0) & (np.abs(yaw_rate) > .08)
        row = {"mode": mode, "samples_100hz": len(rr),
               "xy_step_p95_m": percentiles(np.linalg.norm(df, axis=1))[1],
               "lateral_step_p95_m": percentiles(lat_f)[1],
               "lateral_step_p99_m": percentiles(lat_f)[2],
               "lateral_step_max_m": percentiles(lat_f)[3],
               "straight_gt10mps_samples": int(straight.sum()),
               "straight_lateral_step_p95_m": percentiles(lat_f[straight])[1],
               "turn_gt10mps_samples": int(turn.sum()),
               "turn_lateral_step_p95_m": percentiles(lat_f[turn])[1],
               "F_minus_A_position_p95_m": percentiles(np.linalg.norm(fp-ap, axis=1))[1],
               "F_minus_A_position_max_m": percentiles(np.linalg.norm(fp-ap, axis=1))[3]}
        traj_rows.append(row)
    write_dicts(outdir / "trajectory_100hz_summary.csv", traj_rows)

    print("states:", dict(state_counts), "sources:", dict(source_counts))
    print("events:", {s: (event_counts[s], accepted[s], fused[s]) for s in event_counts})
    print("converter:", conv_rows)
    print("trajectory:", traj_rows)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: analyze_full_capture.py CAPTURE_DIR OUTPUT_DIR")
    summarize_capture(Path(sys.argv[1]), Path(sys.argv[2]))
