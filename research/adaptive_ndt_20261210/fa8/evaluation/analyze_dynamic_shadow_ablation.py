#!/usr/bin/env python3
"""Evaluate synchronized native/shadow FA8 dynamic replay traces against SIM-0 GT."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp


ANCHORS = [("49s", 49.0, "bend_A"), ("85.8s", 85.8, "straight"),
           ("107s", 107.0, "bend_B"), ("118.6s", 118.6, "bend_C_lap0"),
           ("145.3s", 145.3, "bend_D"), ("197.7s", 197.7, "bend_C_lap1")]
HORIZONS = (0.1, 0.5, 1.0, 2.0, 5.0, 10.0)


def read_rows(path: Path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_rows(path: Path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text("")
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def gt_load(path: Path):
    rows = read_rows(path)
    t = np.asarray([int(r["header_ns"]) for r in rows], dtype=np.int64)
    p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
    q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    return t, p, q, rows


def states_load(path: Path, shadow: bool):
    rows = read_rows(path)
    if not rows:
        raise RuntimeError(f"empty state trace {path}")
    prefix = "x1_" if shadow else None
    time_key = "state_stamp_s0" if shadow else "state_header_ns"
    times = np.asarray([int(r[time_key]) for r in rows], dtype=np.int64)
    if np.any(np.diff(times) <= 0):
        raise RuntimeError(f"state Header must be strictly increasing: {path}")
    def values(suffixes):
        return np.asarray([[float(r[(prefix or "") + s]) for s in suffixes] for r in rows])
    if shadow:
        p = values([f"{i}" for i in range(3)])
        v = values([f"{i}" for i in range(3, 6)])
        q = values([f"{i}" for i in range(6, 10)])
        bg = values([f"{i}" for i in range(10, 13)])
        ba = values([f"{i}" for i in range(13, 16)])
        Pdiag = np.asarray([[float(r[f"P1_{i}_{i}"]) for i in range(15)] for r in rows])
    else:
        p = values(["px", "py", "pz"]); v = values(["vx", "vy", "vz"])
        q = values(["qx", "qy", "qz", "qw"])
        bg = values(["bgx", "bgy", "bgz"]); ba = values(["bax", "bay", "baz"])
        Pdiag = np.asarray([[float(r[f"P{i}_{i}"]) for i in range(15)] for r in rows])
    return {"times": times, "p": p, "v": v, "q": q, "bg": bg, "ba": ba,
            "Pdiag": Pdiag, "rows": rows}


def interp_state(s, target_ns: int, lever):
    t = s["times"]
    if target_ns < t[0] or target_ns > t[-1]:
        raise RuntimeError(f"target {target_ns} outside state trace [{t[0]}, {t[-1]}]")
    hi = int(np.searchsorted(t, target_ns, side="left")); hi = min(hi, len(t)-1)
    lo = max(hi-1, 0)
    alpha = 0.0 if hi == lo else (target_ns - t[lo]) / (t[hi] - t[lo])
    lerp = lambda a: a[lo] * (1-alpha) + a[hi] * alpha
    quat = Rotation.from_quat(s["q"][[lo, hi]])
    rot = (quat[0] if hi == lo else
           Slerp(t[[lo, hi]].astype(float), quat)(np.asarray([target_ns], dtype=float))[0])
    p_imu, velocity = lerp(s["p"]), lerp(s["v"])
    p_base = p_imu - rot.apply(lever)
    return {"p_imu": p_imu, "p_base": p_base, "v_map": velocity,
            "v_body": rot.inv().apply(velocity), "rotation": rot,
            "bg": lerp(s["bg"]), "ba": lerp(s["ba"]), "Pdiag": lerp(s["Pdiag"]),
            "nearest_state_delta_ns": min(abs(target_ns-int(t[lo])), abs(target_ns-int(t[hi]))),
            "nearest_state_header_ns": int(t[lo] if abs(target_ns-int(t[lo])) <= abs(target_ns-int(t[hi])) else t[hi])}


def gt_eval(t, p, q, target_ns):
    if target_ns < t[0] or target_ns > t[-1]:
        raise RuntimeError("target outside GT Header range")
    hi = min(int(np.searchsorted(t, target_ns, side="left")), len(t)-1)
    lo = max(hi-1, 0)
    a = 0.0 if hi == lo else (target_ns-t[lo])/(t[hi]-t[lo])
    pos = p[lo]*(1-a)+p[hi]*a
    rot = Slerp(t[[lo, hi]].astype(float), Rotation.from_quat(q[[lo, hi]]))(
        np.asarray([target_ns], dtype=float))[0]
    return pos, rot


def gt_motion_table(t, p, q):
    """Precompute centered GT kinematics once; repeated per-frame Slerp is costly."""
    dt = (t[2:] - t[:-2]).astype(float) * 1e-9
    velocity = (p[2:] - p[:-2]) / dt[:, None]
    yaw = np.unwrap(Rotation.from_quat(q).as_euler("xyz")[:, 2])
    wz = (yaw[2:] - yaw[:-2]) / dt
    speed = np.linalg.norm(velocity[:, :2], axis=1)
    curvature = np.divide(wz, speed, out=np.full_like(wz, np.nan), where=speed > 1e-6)
    return velocity, speed, curvature


def gt_motion(t, motion, target_ns):
    idx = int(np.searchsorted(t, target_ns)); idx = min(max(idx, 1), len(t)-2)
    velocity, speed, curvature = motion
    j = idx - 1
    return float(speed[j]), float(curvature[j]), velocity[j]


def pose_error(state, gt_pos, gt_rot):
    d = state["p_base"] - gt_pos
    forward = gt_rot.apply([1., 0., 0.]); forward[2] = 0
    forward /= max(np.linalg.norm(forward), 1e-12)
    left = np.asarray([-forward[1], forward[0], 0.])
    yaw_gt = gt_rot.as_euler("xyz")[2]
    yaw_est = state["rotation"].as_euler("xyz")[2]
    dyaw = (yaw_est-yaw_gt+math.pi)%(2*math.pi)-math.pi
    return {"signed_lateral_m": float(d@left), "signed_longitudinal_m": float(d@forward),
            "xy_m": float(np.linalg.norm(d[:2])), "z_m": float(d[2]),
            "yaw_deg": math.degrees(dyaw)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--runs-json", type=Path, required=True,
                    help="JSON object with md_lidar, me_lidar, md_no_lidar, me_no_lidar run directories")
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    gt_t, gt_p, gt_q, _ = gt_load(args.gt)
    motion = gt_motion_table(gt_t, gt_p, gt_q)
    runs = json.loads(args.runs_json.read_text())
    out, gates = [], {}
    for key, run_dir_text in runs.items():
        run_dir = Path(run_dir_text)
        result = json.loads((run_dir.parent / "qualification.json").read_text())
        run_result = json.loads((run_dir / "result.json").read_text())
        if run_result.get("status") != "PASS" or not run_result.get("continuous_playback_complete"):
            raise RuntimeError(f"run is not complete: {run_dir}")
        prm = yaml.safe_load((run_dir / "parameters.yaml").read_text())["/**"]["ros__parameters"]
        lever = np.asarray(prm["extrinsics"]["imu_bosch"][:3], dtype=float)
        primary = states_load(run_dir / "state_trace.csv", False)
        shadow = states_load(run_dir / "shadow_trace.csv", True)
        mode = "M-D" if key.startswith("md_") else "M-E"
        lidar = not key.endswith("_no_lidar")
        gates[key] = {"qualification": result["status"], "continuous_complete": True,
                      "domain_id": run_result["domain_id"], "lidar_enabled": lidar,
                      "shadow_mode": mode, "state_rows_mc": len(primary["times"]),
                      "state_rows_shadow": len(shadow["times"]),
                      "actual_receive_counts": run_result["final_receive_counts"],
                      "expected_receive_counts": run_result["expected_total_counts"],
                      "input_counts_match": run_result["final_receive_counts"] == run_result["expected_total_counts"]}
        for label, anchor_s, physical in ANCHORS:
            for horizon in HORIZONS:
                target = int(gt_t[0] + round((anchor_s+horizon)*1e9))
                gt_pos, gt_rot = gt_eval(gt_t, gt_p, gt_q, target)
                speed, curvature, gt_velocity = gt_motion(gt_t, motion, target)
                native = interp_state(primary, target, lever)
                alt = interp_state(shadow, target, lever)
                en, ea = pose_error(native, gt_pos, gt_rot), pose_error(alt, gt_pos, gt_rot)
                row = {"pair": key, "lidar_enabled": lidar, "arm": mode,
                       "anchor": label, "physical_bend_id": physical,
                       "same_physical_as_118_6_197_7": physical.startswith("bend_C"),
                       "requested_horizon_s": horizon, "target_header_ns": target,
                       "selected_state_header_mc_ns": native["nearest_state_header_ns"],
                       "selected_state_header_shadow_ns": alt["nearest_state_header_ns"],
                       "nearest_mc_sample_delta_ns": native["nearest_state_delta_ns"],
                       "nearest_shadow_sample_delta_ns": alt["nearest_state_delta_ns"],
                       "gt_speed_mps": speed, "gt_curvature_inv_m": curvature,
                       "high_speed_bend_at_target": speed >= 25 and abs(curvature) >= .005,
                       "gt_vx_body_mps": float(gt_rot.inv().apply(gt_velocity)[0]),
                       "gt_vy_body_mps": float(gt_rot.inv().apply(gt_velocity)[1])}
                for prefix, state, err in (("mc", native, en), ("alternative", alt, ea)):
                    for name, value in err.items(): row[f"{prefix}_{name}"] = value
                    for axis, value in zip(("vx", "vy", "vz"), state["v_body"]):
                        row[f"{prefix}_body_{axis}_mps"] = float(value)
                    for axis, value in zip(("bgx", "bgy", "bgz"), state["bg"]):
                        row[f"{prefix}_{axis}_radps"] = float(value)
                    for axis, value in zip(("bax", "bay", "baz"), state["ba"]):
                        row[f"{prefix}_{axis}_mps2"] = float(value)
                    for i, value in enumerate(state["Pdiag"]): row[f"{prefix}_Pdiag_{i}"] = float(value)
                for name in ("signed_lateral_m", "signed_longitudinal_m", "xy_m", "yaw_deg"):
                    row[f"alternative_minus_mc_{name}"] = ea[name] - en[name]
                    row[f"mc_abs_{name}"] = abs(en[name])
                    row[f"alternative_abs_{name}"] = abs(ea[name])
                    row[f"abs_error_improvement_{name}"] = abs(en[name]) - abs(ea[name])
                branch_dp = alt["p_base"] - native["p_base"]
                forward = gt_rot.apply([1., 0., 0.]); forward[2] = 0
                forward /= max(np.linalg.norm(forward), 1e-12)
                left = np.asarray([-forward[1], forward[0], 0.])
                row["branch_relative_lateral_m"] = float(branch_dp @ left)
                row["branch_relative_longitudinal_m"] = float(branch_dp @ forward)
                row["branch_relative_xy_m"] = float(np.linalg.norm(branch_dp[:2]))
                row["branch_relative_yaw_deg"] = ea["yaw_deg"] - en["yaw_deg"]
                for i, axis in enumerate(("vx", "vy", "vz")):
                    row[f"branch_relative_body_{axis}_mps"] = float(alt["v_body"][i] - native["v_body"][i])
                row["branch_relative_bgz_radps"] = float(alt["bg"][2] - native["bg"][2])
                interval = (gt_t >= gt_t[0]+int(anchor_s*1e9)) & (gt_t <= target)
                interval_speed = motion[1][np.clip(np.searchsorted(gt_t, gt_t[interval]), 1, len(gt_t)-2)-1]
                interval_curve = motion[2][np.clip(np.searchsorted(gt_t, gt_t[interval]), 1, len(gt_t)-2)-1]
                row["requested_interval_high_speed_bend_fraction"] = float(np.mean(
                    (interval_speed >= 25) & (np.abs(interval_curve) >= .005))) if len(interval_speed) else 0.0
                out.append(row)
    write_rows(args.output / "dynamic_horizon_comparison.csv", out)
    (args.output / "dynamic_run_qualification.json").write_text(json.dumps(gates, indent=2)+"\n")
    print(json.dumps({"rows": len(out), "runs": gates}, indent=2))


if __name__ == "__main__":
    main()
