#!/usr/bin/env python3
"""Recompute NM8 paired gain-ablation summaries from full-precision shadow CSVs."""
import argparse
import csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

LEVER_IMU_BASE = np.array([1.465, -0.172, 0.353])
WINDOWS_S = (49.1, 85.8, 118.6, 145.3, 197.7)
HORIZONS_S = (5.0, 10.0)


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, required=True, help="external NM8 result directory")
    args = ap.parse_args()
    root = args.root
    gt = read_csv(root / "sim0_ground_truth_map_base.csv")
    gt_t = np.array([int(r["header_ns"]) * 1e-9 for r in gt])
    gt_p = np.array([[float(r[k]) for k in ("x", "y", "z")] for r in gt])
    gt_q = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in gt])
    gt_rot = Rotation.from_quat(gt_q)
    slerp = Slerp(gt_t, gt_rot)

    def ground_truth(stamp_ns):
        sec = stamp_ns * 1e-9
        i = int(np.searchsorted(gt_t, sec).clip(1, len(gt_t) - 1))
        a = (sec - gt_t[i - 1]) / (gt_t[i] - gt_t[i - 1])
        return gt_p[i - 1] * (1.0 - a) + gt_p[i] * a, slerp([sec])[0]

    def pose(row, arm):
        p_imu = np.array([float(row[f"x{arm}_{i}"]) for i in range(3)])
        q = np.array([float(row[f"x{arm}_{i}"]) for i in range(6, 10)])
        rot = Rotation.from_quat(q)
        return p_imu - rot.apply(LEVER_IMU_BASE), rot

    outputs = []
    for mode, prefix in ((1, "k1"), (2, "k2"), (3, "k3")):
        rows = read_csv(root / f"{prefix}_shadow_states.csv")
        init = next(r for r in rows if r["source"] == "INITIALIZE")
        t0 = int(init["state_stamp_n0"])
        for window in WINDOWS_S:
            for horizon in HORIZONS_S:
                start_target = t0 + int(window * 1e9)
                end_target = t0 + int((window + horizon) * 1e9)
                start_row = min(rows, key=lambda r: abs(int(r["state_stamp_n0"]) - start_target))
                end_row = min(rows, key=lambda r: abs(int(r["state_stamp_n0"]) - end_target))
                t_start = int(start_row["state_stamp_n0"])
                t_end = int(end_row["state_stamp_n0"])
                gt0, _ = ground_truth(t_start)
                gt1, qgt1 = ground_truth(t_end)
                forward = qgt1.apply([1.0, 0.0, 0.0])
                lateral = np.array([-forward[1], forward[0], 0.0])
                lateral /= np.linalg.norm(lateral)
                out = {
                    "mode": mode, "window_offset_s": window, "requested_horizon_s": horizon,
                    "actual_horizon_s": (t_end - t_start) * 1e-9,
                    "start_checkpoint_error_s": (t_start - start_target) * 1e-9,
                    "end_checkpoint_error_s": (t_end - end_target) * 1e-9,
                    "state_stamp_start_ns": t_start, "state_stamp_end_ns": t_end,
                    "n0_s0_event_sequence_identity": "same_process_shadow",
                }
                for arm, label in ((0, "K0"), (1, f"K{mode}")):
                    p0, _ = pose(start_row, arm)
                    p1, q1 = pose(end_row, arm)
                    absolute = p1 - gt1
                    relative = (p1 - p0) - (gt1 - gt0)
                    out[label + "_abs_xy_m"] = float(np.linalg.norm(absolute[:2]))
                    out[label + "_abs_lateral_signed_m"] = float(absolute @ lateral)
                    out[label + "_abs_longitudinal_signed_m"] = float(absolute @ forward)
                    out[label + "_abs_yaw_deg"] = float((q1 * qgt1.inv()).as_euler("xyz", degrees=True)[2])
                    out[label + "_relative_xy_m"] = float(np.linalg.norm(relative[:2]))
                    out[label + "_relative_lateral_signed_m"] = float(relative @ lateral)
                for metric in ("abs_xy_m", "abs_lateral_signed_m", "abs_longitudinal_signed_m", "abs_yaw_deg", "relative_xy_m"):
                    out[f"delta_{metric}_candidate_minus_K0"] = out[f"K{mode}_{metric}"] - out[f"K0_{metric}"]
                outputs.append(out)
    dest = root / "fixed_lidar_gain_ablation_recomputed.csv"
    with dest.open("w", newline="") as f:
        fieldnames = list(dict.fromkeys(k for row in outputs for k in row))
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(outputs)

    # Completed no-LiDAR full-span branch pair: preserve it as a separate stress run.
    nopath = root / "k3_nolidar_shadow_states.csv"
    if nopath.exists() and nopath.stat().st_size:
        rows = read_csv(nopath)
        valid = [r for r in rows if r["source"] != "INITIALIZE" and int(r["state_stamp_n0"]) > 0]
        stats = []
        for arm, label in ((0, "K0"), (1, "K3")):
            vals = {k: [] for k in ("xy", "lat", "long", "yaw", "z")}
            for row in valid:
                stamp = int(row["state_stamp_n0"])
                if stamp < gt_t[0] * 1e9 or stamp > gt_t[-1] * 1e9:
                    continue
                pg, qg = ground_truth(stamp)
                pb, q = pose(row, arm)
                e = pb - pg
                forward = qg.apply([1.0, 0.0, 0.0])
                lateral = np.array([-forward[1], forward[0], 0.0])
                lateral /= np.linalg.norm(lateral)
                vals["xy"].append(float(np.linalg.norm(e[:2])))
                vals["lat"].append(float(e @ lateral))
                vals["long"].append(float(e @ forward))
                vals["yaw"].append(float((q * qg.inv()).as_euler("xyz", degrees=True)[2]))
                vals["z"].append(float(e[2]))
            summary = {"arm": label, "n": len(vals["xy"])}
            for metric, values in vals.items():
                v = np.asarray(values)
                summary.update({f"{metric}_rmse": float(np.sqrt(np.mean(v * v))),
                                f"{metric}_median_abs": float(np.median(np.abs(v))),
                                f"{metric}_p95_abs": float(np.percentile(np.abs(v), 95)),
                                f"{metric}_max_abs": float(np.max(np.abs(v)))})
            stats.append(summary)
        with (root / "k3_nolidar_fullspan_recomputed.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(stats[0]))
            writer.writeheader()
            writer.writerows(stats)
    print(f"wrote {dest}")


if __name__ == "__main__":
    main()
