#!/usr/bin/env python3
"""Evaluate exact-Header synchronized K0/shadow local-motion horizons."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

LEVER_IMU_BASE = np.array([1.465, -0.172, 0.353])
HORIZONS = (0.1, 0.5, 1.0, 2.0, 5.0, 10.0)


def read_csv(p):
    with p.open(newline="") as f:
        return list(csv.DictReader(f))


def gt_at(stamp_ns, gt_t, gt_p, gt_slerp):
    t = stamp_ns * 1e-9
    i = int(np.searchsorted(gt_t, t).clip(1, len(gt_t) - 1))
    a = (t - gt_t[i - 1]) / (gt_t[i] - gt_t[i - 1])
    return gt_p[i - 1] * (1 - a) + gt_p[i] * a, gt_slerp([t])[0]


def state_pose(row, arm):
    p_imu = np.array([float(row[f"x{arm}_{i}"]) for i in range(3)])
    q = np.array([float(row[f"x{arm}_{i}"]) for i in range(6, 10)])
    rot = Rotation.from_quat(q)
    return p_imu - rot.apply(LEVER_IMU_BASE), rot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--window-s", type=float, required=True)
    ap.add_argument("--gt-origin-ns", type=int, default=1796629144183373000)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    rows = read_csv(a.run / "shadow_states.csv")
    rows = [r for r in rows if r.get("state_stamp_n0") and r.get("x0_0")]
    if not rows:
        raise RuntimeError("no shadow snapshots")
    gt_rows = read_csv(a.gt)
    gt_t = np.asarray([int(r["header_ns"]) * 1e-9 for r in gt_rows])
    gt_p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in gt_rows])
    gt_q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in gt_rows])
    gt_slerp = Slerp(gt_t, Rotation.from_quat(gt_q))
    origins = {}
    for arm in (0, 1):
        target = a.gt_origin_ns + round(a.window_s * 1e9)
        r0 = min(rows, key=lambda x: abs(int(x["state_stamp_n0"]) - target))
        origins[arm] = (r0, state_pose(r0, arm), gt_at(int(r0["state_stamp_n0"]), gt_t, gt_p, gt_slerp))
    out = []
    for horizon in HORIZONS:
        target = a.gt_origin_ns + round((a.window_s + horizon) * 1e9)
        end = min(rows, key=lambda x: abs(int(x["state_stamp_n0"]) - target))
        stamp = int(end["state_stamp_n0"])
        pgt, qgt = gt_at(stamp, gt_t, gt_p, gt_slerp)
        base = {"window_s": a.window_s, "requested_horizon_s": horizon,
                "actual_horizon_s": (stamp - int(origins[0][0]["state_stamp_n0"])) * 1e-9,
                "actual_target_error_ms": (stamp - target) * 1e-6,
                "state_stamp_ns": stamp,
                "ros_now_ns": end.get("ros_now_ns", ""),
                "held_imu_stamp_ns": end.get("held_imu_n0", "")}
        for arm, label in ((0, "K0"), (1, "shadow")):
            p, q = state_pose(end, arm)
            e = p - pgt
            fwd = qgt.apply([1, 0, 0]); fwd[2] = 0; fwd /= np.linalg.norm(fwd)
            lat = np.array([-fwd[1], fwd[0], 0.0])
            p0, q0 = origins[arm][1]
            t0, qg0 = origins[arm][2]
            dt_world = (p - p0) - (pgt - t0)
            rel_est_t = q0.inv().apply(p - p0)
            rel_gt_t = qg0.inv().apply(pgt - t0)
            rel_rot_error = (qg0.inv() * qgt).inv() * (q0.inv() * q)
            base.update({f"{label}_abs_xy_m": float(np.linalg.norm(e[:2])),
                         f"{label}_abs_lateral_signed_m": float(e @ lat),
                         f"{label}_abs_longitudinal_signed_m": float(e @ fwd),
                         f"{label}_abs_yaw_error_deg": float(np.degrees((qgt.inv() * q).as_euler("xyz")[2])),
                         f"{label}_world_relative_xy_error_m": float(np.linalg.norm(dt_world[:2])),
                         f"{label}_body_relative_translation_error_m": float(np.linalg.norm(rel_est_t - rel_gt_t)),
                         f"{label}_body_relative_yaw_error_deg": float(np.degrees(rel_rot_error.as_euler("xyz")[2])),
                         f"{label}_roll_error_deg": float(np.degrees((qgt.inv() * q).as_euler("xyz")[0])),
                         f"{label}_pitch_error_deg": float(np.degrees((qgt.inv() * q).as_euler("xyz")[1]))})
        base["candidate_minus_K0_relative_xy_m"] = base["shadow_body_relative_translation_error_m"] - base["K0_body_relative_translation_error_m"]
        base["candidate_minus_K0_abs_xy_m"] = base["shadow_abs_xy_m"] - base["K0_abs_xy_m"]
        out.append(base)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
    print(json.dumps({"run": str(a.run), "window_s": a.window_s, "rows": len(out),
                      "max_shadow_vs_primary_position_difference_m": max(float(r["p_error_m"]) for r in rows)}, indent=2))


if __name__ == "__main__":
    main()
