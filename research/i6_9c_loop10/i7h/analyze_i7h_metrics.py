#!/usr/bin/env python3
"""Re-evaluate I7-G trajectories with a common base_link reference point."""
import csv
import math
import sys
from pathlib import Path

import numpy as np


LEVER_XY = np.array([1.465, 0.172])  # base_link -> IMU, expressed in base_link


def pct(x):
    a = np.asarray(x, dtype=float)
    return [float(np.percentile(a, q)) for q in (50, 95, 99, 100)] if a.size else [math.nan] * 4


def base_positions(p, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    rx = c * LEVER_XY[0] - s * LEVER_XY[1]
    ry = s * LEVER_XY[0] + c * LEVER_XY[1]
    return p - np.column_stack((rx, ry))


def evaluate(stamp, p_imu, v_map_imu, yaw, position_is_base=False):
    order = np.argsort(stamp)
    stamp, p_imu, v_map_imu, yaw = stamp[order], p_imu[order], v_map_imu[order], np.unwrap(yaw[order])
    keep = np.r_[True, np.diff(stamp) > 0]
    stamp, p_imu, v_map_imu, yaw = stamp[keep], p_imu[keep], v_map_imu[keep], yaw[keep]
    dt = np.diff(stamp) * 1e-9
    valid = (dt > .005) & (dt < .015)
    p_base = p_imu if position_is_base else base_positions(p_imu, yaw)
    dp_imu = np.diff(p_imu, axis=0)
    dp = np.diff(p_base, axis=0)
    yaw_mid = .5 * (yaw[1:] + yaw[:-1])
    forward = np.column_stack((np.cos(yaw_mid), np.sin(yaw_mid)))
    lateral = np.column_stack((-np.sin(yaw_mid), np.cos(yaw_mid)))
    yaw_rate = np.diff(yaw) / dt
    # Convert IMU-origin map velocity to the base_link origin.  The planar
    # lever derivative is omega x R*lever and is evaluated at the slot midpoint.
    c, s = np.cos(yaw_mid), np.sin(yaw_mid)
    lever_map = np.column_stack((c * LEVER_XY[0] - s * LEVER_XY[1],
                                 s * LEVER_XY[0] + c * LEVER_XY[1]))
    lever_velocity = yaw_rate[:, None] * np.column_stack((-lever_map[:, 1], lever_map[:, 0]))
    v_base = .5 * (v_map_imu[1:] + v_map_imu[:-1])
    if not position_is_base:
        v_base -= lever_velocity
    residual = dp - v_base * dt[:, None]
    long_step = np.sum(dp * forward, axis=1)
    lat_step = np.sum(dp * lateral, axis=1)
    imu_lat_step = np.sum(dp_imu * lateral, axis=1)
    long_res = np.sum(residual * forward, axis=1)
    lat_res = np.sum(residual * lateral, axis=1)
    acceleration = np.diff(v_base, axis=0) / dt[1:, None]
    jerk = np.diff(acceleration, axis=0) / dt[2:, None]
    return {
        "samples": int(len(stamp)),
        "base_lateral_step_abs_m": pct(np.abs(lat_step[valid])),
        "input_position_lateral_step_abs_m": pct(np.abs(imu_lat_step[valid])),
        "integrated_lateral_velocity_abs_m": pct(np.abs(np.sum(v_base * lateral, axis=1) * dt)[valid]),
        "base_longitudinal_step_abs_m": pct(np.abs(long_step[valid])),
        "position_velocity_residual_abs_m": pct(np.linalg.norm(residual[valid], axis=1)),
        "lateral_position_velocity_residual_abs_m": pct(np.abs(lat_res[valid])),
        "longitudinal_position_velocity_residual_abs_m": pct(np.abs(long_res[valid])),
        "yaw_step_abs_rad": pct(np.abs(np.diff(yaw)[valid])),
        "yaw_rate_abs_radps": pct(np.abs(yaw_rate[valid])),
        "acceleration_norm_mps2": pct(np.linalg.norm(acceleration, axis=1)),
        "jerk_norm_mps3": pct(np.linalg.norm(jerk, axis=1)),
    }


def load_candidates(path):
    modes = {m: [] for m in ("A", "F2", "F3", "F5")}
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            mode = r["mode"]
            # A must always use the DelayedReplay A columns.  Earlier analysis
            # used F_* for every mode, so the nominal A row actually read F1.
            prefix = "A" if mode == "A" else "F"
            modes[mode].append((int(r["stamp_ns"]), float(r[prefix + "_px"]),
                                float(r[prefix + "_py"]), float(r[prefix + "_vx"]),
                                float(r[prefix + "_vy"]), float(r[prefix + "_yaw"])))
    return modes


def load_original(path):
    rows = []
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            t = float(r["header_time_s"])
            yaw = float(r["yaw"])
            vx, vy = float(r["vx"]), float(r["vy"])
            # Original EKF CSV twist is base_link. Rotate it to map for the
            # common position-versus-velocity residual calculation.
            c, s = math.cos(yaw), math.sin(yaw)
            rows.append((round(t * 1e9), float(r["x"]), float(r["y"]),
                         c * vx - s * vy, s * vx + c * vy, yaw))
    return rows


def same_header_corrections(trace):
    corrections, previous = [], None
    with trace.open(newline="") as f:
        for r in csv.DictReader(f):
            p = np.array([float(r["px"]), float(r["py"])])
            qx, qy, qz, qw = (float(r[k]) for k in ("qx", "qy", "qz", "qw"))
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            pb = base_positions(p[None, :], np.array([yaw]))[0]
            if r["source"] == "LIDAR" and r["fused"] == "1" and previous is not None:
                # A delayed replay update leaves the frontier Header unchanged;
                # consecutive posterior states therefore expose its actual
                # same-time correction without mixing in vehicle propagation.
                if int(r["frontier_before_ns"]) == int(r["frontier_after_ns"]):
                    delta = pb - previous[0]
                    fwd = np.array([math.cos(yaw), math.sin(yaw)])
                    lat = np.array([-fwd[1], fwd[0]])
                    corrections.append((abs(float(delta @ fwd)), abs(float(delta @ lat)),
                                        float(np.linalg.norm(delta))))
            previous = (pb, yaw)
    a = np.asarray(corrections)
    return {"samples": len(corrections), "longitudinal_abs_m": pct(a[:, 0]),
            "lateral_abs_m": pct(a[:, 1]), "norm_m": pct(a[:, 2])}


def write_summary(path, metrics, corrections):
    with path.open("w", newline="") as f:
        fields = ["mode", "metric", "p50", "p95", "p99", "max"]
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader()
        for mode, data in metrics.items():
            for key, value in data.items():
                if isinstance(value, list):
                    w.writerow(dict(zip(fields, [mode, key] + value)))
        for key, value in corrections.items():
            if isinstance(value, list):
                w.writerow(dict(zip(fields, ["A_LIDAR_CORRECTION", key] + value)))


def main(root, original, outdir):
    outdir.mkdir(parents=True, exist_ok=True)
    modes = load_candidates(root / "f2_f3_f5_trajectory_100hz.csv")
    modes["ORIGINAL_EKF"] = load_original(original)
    metrics = {}
    for mode, rows in modes.items():
        a = np.asarray(rows, dtype=float)
        metrics[mode] = evaluate(a[:, 0], a[:, 1:3], a[:, 3:5], a[:, 5],
                                 position_is_base=(mode == "ORIGINAL_EKF"))
    corrections = same_header_corrections(root / "full_event_trace.csv")
    write_summary(outdir / "i7h_smoothing_metrics.csv", metrics, corrections)
    for mode, data in metrics.items():
        print(mode, "lat_step_p95_mm", data["base_lateral_step_abs_m"][1] * 1e3,
              "lat_residual_p95_mm", data["lateral_position_velocity_residual_abs_m"][1] * 1e3,
              "jerk_p95", data["jerk_norm_mps3"][1])
    print("A same-Header LiDAR correction", corrections)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        raise SystemExit("usage: analyze_i7h_metrics.py FULL_CAPTURE ORIGINAL_EKF_CSV OUTDIR")
    main(Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]))
