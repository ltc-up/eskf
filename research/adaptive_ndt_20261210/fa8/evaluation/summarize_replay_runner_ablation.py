#!/usr/bin/env python3
"""Evaluate short FA8 replay arms at timestamp-matched SIM-0 base-link GT."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("")
        return
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load_ground_truth(path: Path) -> tuple[np.ndarray, np.ndarray, Slerp]:
    rows = read_csv(path)
    stamps = np.asarray([int(row["header_ns"]) for row in rows], dtype=np.int64)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise RuntimeError("GT Header timestamps must be unique and strictly increasing")
    positions = np.asarray([[float(row[key]) for key in ("x", "y", "z")] for row in rows])
    quaternions = np.asarray([[float(row[key]) for key in ("qx", "qy", "qz", "qw")] for row in rows])
    return stamps, positions, Slerp(stamps.astype(float), Rotation.from_quat(quaternions))


def evaluate_trace(trace_path: Path, parameter_path: Path, gt_stamps: np.ndarray,
                   gt_positions: np.ndarray, gt_rotation: Slerp, init_header_ns: int,
                   arm: str, lidar_enabled: bool, qualification: str, run_index: int
                   ) -> list[dict[str, Any]]:
    parameters = yaml.safe_load(parameter_path.read_text())["/**"]["ros__parameters"]
    extrinsic = parameters["extrinsics"]["imu_bosch"]
    lever_base_imu = np.asarray(extrinsic[:3], dtype=float)
    rows = read_csv(trace_path)
    if not rows:
        raise RuntimeError(f"empty estimator trace: {trace_path}")
    if "state_header_ns" not in rows[0]:
        raise RuntimeError("state trace lacks state_header_ns; ROS now is not a valid substitute")
    stamps = np.asarray([int(row["state_header_ns"]) for row in rows], dtype=np.int64)
    if np.any(np.diff(stamps) <= 0):
        raise RuntimeError(f"state trace Header timestamps are not strictly increasing: {trace_path}")
    if stamps[0] < gt_stamps[0] or stamps[-1] > gt_stamps[-1]:
        raise RuntimeError("state trace extends outside the GT time span")
    position_imu = np.asarray([[float(row[key]) for key in ("px", "py", "pz")] for row in rows])
    quaternion = np.asarray([[float(row[key]) for key in ("qx", "qy", "qz", "qw")] for row in rows])
    rotations = Rotation.from_quat(quaternion)
    position_base = position_imu - rotations.apply(np.tile(lever_base_imu, (len(rows), 1)))

    hi = np.searchsorted(gt_stamps, stamps, side="left")
    hi = np.clip(hi, 0, len(gt_stamps) - 1)
    lo = np.clip(hi - 1, 0, len(gt_stamps) - 1)
    fraction = np.divide(stamps - gt_stamps[lo], gt_stamps[hi] - gt_stamps[lo],
                         out=np.zeros(len(stamps), dtype=float), where=gt_stamps[hi] != gt_stamps[lo])
    gt_position = gt_positions[lo] + fraction[:, None] * (gt_positions[hi] - gt_positions[lo])
    gt_rot = gt_rotation(stamps.astype(float))
    forward = gt_rot.apply(np.tile([1.0, 0.0, 0.0], (len(rows), 1)))
    forward[:, 2] = 0.0
    forward /= np.linalg.norm(forward, axis=1)[:, None]
    left = np.column_stack((-forward[:, 1], forward[:, 0], np.zeros(len(rows))))
    error = position_base - gt_position
    lateral = np.sum(error * left, axis=1)
    longitudinal = np.sum(error * forward, axis=1)
    xy = np.linalg.norm(error[:, :2], axis=1)
    yaw_gt = gt_rot.as_euler("xyz")[:, 2]
    yaw_est = rotations.as_euler("xyz")[:, 2]
    yaw_error = (yaw_est - yaw_gt + math.pi) % (2 * math.pi) - math.pi
    initial_lateral, initial_longitudinal, initial_xy = lateral[0], longitudinal[0], xy[0]

    out = []
    for i, row in enumerate(rows):
        out.append({
            "arm": arm, "run_index": run_index, "qualification_status": qualification,
            "lidar_enabled": lidar_enabled, "init_header_ns": init_header_ns,
            "state_header_ns": int(stamps[i]), "elapsed_from_init_s": (int(stamps[i]) - init_header_ns) * 1e-9,
            "ros_now_ns": int(row["ros_now_ns"]),
            "ros_now_minus_state_header_ns": int(row["ros_now_ns"]) - int(stamps[i]),
            "steady_time_ns": int(row["steady_time_ns"]),
            "event_cutoff_id": int(row["event_cutoff_id"]),
            "base_x_m": float(position_base[i, 0]), "base_y_m": float(position_base[i, 1]),
            "base_z_m": float(position_base[i, 2]),
            "gt_x_m": float(gt_position[i, 0]), "gt_y_m": float(gt_position[i, 1]),
            "signed_lateral_error_m": float(lateral[i]),
            "signed_longitudinal_error_m": float(longitudinal[i]), "xy_error_m": float(xy[i]),
            "yaw_error_deg": math.degrees(float(yaw_error[i])),
            "delta_abs_lateral_from_first_m": abs(float(lateral[i])) - abs(float(initial_lateral)),
            "delta_abs_longitudinal_from_first_m": abs(float(longitudinal[i])) - abs(float(initial_longitudinal)),
            "delta_xy_from_first_m": float(xy[i]) - float(initial_xy),
        })
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True,
                        help="replay repair output directory containing fa8_{mc,md,me}_10s* folders")
    parser.add_argument("--ground-truth", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    gt_stamps, gt_positions, gt_rotation = load_ground_truth(args.ground_truth)
    all_rows: list[dict[str, Any]] = []
    qualifications = {}
    for lidar_suffix in ("", "_no_lidar"):
        for arm in ("mc", "md", "me"):
            run_root = args.archive / f"fa8_{arm}_10s{lidar_suffix}"
            report = json.loads((run_root / "qualification.json").read_text())
            qualifications[run_root.name] = report["status"]
            manifest = json.loads((run_root / "prepared_input_manifest.json").read_text())
            init_header_ns = int(manifest["initialization_header_ns"])
            for run_index in range(1, 4):
                run_dir = run_root / f"run_{run_index:02d}"
                parameters = yaml.safe_load((run_dir / "parameters.yaml").read_text())["/**"]["ros__parameters"]
                rows = evaluate_trace(run_dir / "state_trace.csv", run_dir / "parameters.yaml",
                                      gt_stamps, gt_positions, gt_rotation, init_header_ns,
                                      arm.upper(), bool(parameters["use_lidar_pose"]), report["status"], run_index)
                all_rows.extend(rows)
    write_csv(args.output / "motion_prediction_per_frame.csv", all_rows)

    horizons = (0.1, 0.5, 1.0, 2.0, 5.0, 10.0)
    summaries = []
    for arm in ("mc", "md", "me"):
        for lidar_suffix in ("", "_no_lidar"):
            run_root = args.archive / f"fa8_{arm}_10s{lidar_suffix}"
            report = json.loads((run_root / "qualification.json").read_text())
            manifest = json.loads((run_root / "prepared_input_manifest.json").read_text())
            init_ns = int(manifest["initialization_header_ns"])
            for horizon in horizons:
                target_ns = init_ns + int(round(horizon * 1e9))
                for run_index in range(1, 4):
                    candidates = [row for row in all_rows if row["arm"] == arm.upper() and
                                  row["run_index"] == run_index and
                                  row["lidar_enabled"] == (not bool(lidar_suffix))]
                    if not candidates:
                        raise RuntimeError("missing arm trace rows during horizon summary")
                    selected = min(candidates, key=lambda row: abs(row["state_header_ns"] - target_ns))
                    summaries.append({
                        "arm": arm.upper(), "mode": {"mc": 0, "md": 1, "me": 2}[arm],
                        "lidar_enabled": selected["lidar_enabled"], "run_index": run_index,
                        "qualification_status": report["status"], "requested_horizon_s": horizon,
                        "selected_header_ns": selected["state_header_ns"],
                        "selected_elapsed_s": selected["elapsed_from_init_s"],
                        "requested_horizon_error_s": selected["elapsed_from_init_s"] - horizon,
                        "ros_now_minus_state_header_ns": selected["ros_now_minus_state_header_ns"],
                        "event_cutoff_id": selected["event_cutoff_id"],
                        "signed_lateral_error_cm": selected["signed_lateral_error_m"] * 100,
                        "signed_longitudinal_error_cm": selected["signed_longitudinal_error_m"] * 100,
                        "xy_error_cm": selected["xy_error_m"] * 100,
                        "yaw_error_deg": selected["yaw_error_deg"],
                        "delta_abs_lateral_from_first_cm": selected["delta_abs_lateral_from_first_m"] * 100,
                        "delta_abs_longitudinal_from_first_cm": selected["delta_abs_longitudinal_from_first_m"] * 100,
                        "delta_xy_from_first_cm": selected["delta_xy_from_first_m"] * 100,
                    })
    write_csv(args.output / "motion_prediction.csv", summaries)
    ref_manifest = json.loads((args.archive / "fa8_mc_10s_no_lidar" / "prepared_input_manifest.json").read_text())
    route_start_ns = int(ref_manifest["initialization_header_ns"])
    route_end_ns = route_start_ns + int(10e9)
    gt_lo = int(np.searchsorted(gt_stamps, route_start_ns, side="right") - 1)
    gt_hi = int(np.searchsorted(gt_stamps, route_end_ns, side="left"))
    gt_lo = max(gt_lo, 0)
    gt_hi = min(gt_hi, len(gt_stamps) - 1)
    route_stamps = np.concatenate(([route_start_ns], gt_stamps[(gt_stamps > route_start_ns) & (gt_stamps < route_end_ns)], [route_end_ns]))
    route_stamps = np.unique(route_stamps)
    route_positions = np.column_stack([np.interp(route_stamps, gt_stamps, gt_positions[:, axis]) for axis in range(3)])
    route_rotations = gt_rotation(route_stamps.astype(float))
    route_yaw = route_rotations.as_euler("xyz")[:, 2]
    yaw_delta = (np.diff(route_yaw) + math.pi) % (2 * math.pi) - math.pi
    route_distance = float(np.linalg.norm(np.diff(route_positions, axis=0), axis=1).sum())
    net_displacement = float(np.linalg.norm(route_positions[-1, :2] - route_positions[0, :2]))
    total_abs_yaw_deg = float(np.degrees(np.abs(yaw_delta).sum()))
    yaw_change_deg = float(np.degrees((route_yaw[-1] - route_yaw[0] + math.pi) % (2 * math.pi) - math.pi))
    physical_status = "NOT_RUN" if route_distance < 1.0 and total_abs_yaw_deg < 1.0 else "DIAGNOSTIC_ONLY"
    bend_row = {
        "status": physical_status, "initialization_header_ns": route_start_ns,
        "window_end_header_ns": route_end_ns, "window_duration_s": 10.0,
        "gt_path_length_m": route_distance, "gt_net_xy_displacement_m": net_displacement,
        "gt_yaw_change_deg": yaw_change_deg, "gt_total_absolute_yaw_change_deg": total_abs_yaw_deg,
        "independent_physical_bends": 0 if physical_status == "NOT_RUN" else "not_classified",
        "reason": "the qualified initialization window is stationary/low-motion and does not contain a physical bend" if physical_status == "NOT_RUN" else "short-window motion only; not a bend-generalization test",
    }
    write_csv(args.output / "physical_bend_comparison.csv", [bend_row])
    status = {"qualifications": qualifications,
              "input_identity_sha256": json.loads((args.archive / "fa8_mc_10s_no_lidar/qualification.json").read_text())["input_bag_sha256"],
              "state_trace_reference": "ESKF internal IMU-origin state transformed to base_link using each run's configured imu_bosch extrinsic",
              "gt_contract": "sim0_ground_truth_map_base.csv interpolated at each state trace Header using linear position and quaternion Slerp",
              "physical_segment": bend_row,
              "limitations": [
                  "the available initialpose3d supports only the first 10 s segment; it is effectively stationary and does not cover independent bends",
                  "the LiDAR-active arms test velocity intervention under LiDAR corrections; the no-LiDAR arms are the drift test",
                  "M-E suppresses post-initialization Kistler and Wheel updates but shares the Kistler-seeded initialization state",
                  "M-D no-LiDAR passed all playback/input gates but did not pass the frozen 1e-6 whole-trajectory repeatability gate (max difference is retained)",
                  "these short-window outcomes do not estimate highway/high-slip performance or cross-bend generalization"]}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "motion_ablation_summary.json").write_text(json.dumps(status, indent=2) + "\n")
    print(json.dumps(status, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
