#!/usr/bin/env python3
"""Score one SIM-8 closed-loop run: GT pose metrics plus event-trace audits.

GT is read offline only. The fault window is mapped from the input manifest's
first front-LiDAR Header, matching the injection definition in
research/sim7/prepare_closed_loop_input.py.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim6b"))
import sim6b_common as C


def pose_rows(run, topic, type_name, nested):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    messages = C.read_msgs(run / "output", topic, type_name)
    t, p, q = [], [], []
    for m in messages:
        pose = m.pose.pose if nested else m.pose
        t.append(C.stamp(m.header))
        p.append([pose.position.x, pose.position.y, pose.position.z])
        q.append([pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w])
    order = np.argsort(t)
    t, p, q = np.asarray(t)[order], np.asarray(p)[order], np.asarray(q)[order]
    unique = np.r_[True, np.diff(t) > 1e-6]
    return t[unique], p[unique], Rotation.from_quat(q[unique])


def summarize(values):
    x = np.asarray(values, dtype=float)
    if not x.size:
        return None
    return {"n": int(x.size), "rmse": float(np.sqrt(np.mean(x * x))),
            "p95_abs": float(np.percentile(abs(x), 95)),
            "p99_abs": float(np.percentile(abs(x), 99)),
            "max_abs": float(np.max(abs(x)))}


def score_pose(gt, pose, span):
    t, p, q = pose
    valid = (t >= gt["t"][0]) & (t <= gt["t"][-1])
    if span:
        valid &= (t >= span[0]) & (t < span[1])
    t, p, q = t[valid], p[valid], q[valid]
    if not t.size:
        return None
    gp = np.column_stack([np.interp(t, gt["t"], gt["p"][:, i]) for i in range(3)])
    gq = Slerp(gt["t"], gt["q"])(t)
    gv = np.column_stack([np.interp(t, gt["t"], gt["v"][:, i]) for i in range(3)])
    tangent = gv[:, :2] / np.maximum(np.linalg.norm(gv[:, :2], axis=1)[:, None], 1e-9)
    normal = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    d = p - gp
    yaw = (q * gq.inv()).as_euler("xyz")[:, 2]
    yaw = (yaw + np.pi) % (2 * np.pi) - np.pi
    return {"t_first": float(t[0]), "t_last": float(t[-1]),
            "xy": summarize(np.linalg.norm(d[:, :2], axis=1)),
            "longitudinal": summarize(np.sum(d[:, :2] * tangent, axis=1)),
            "lateral": summarize(np.sum(d[:, :2] * normal, axis=1)),
            "yaw_deg": summarize(np.degrees(yaw))}


def jump_stats(pose, span):
    t, p, _ = pose
    if span:
        m = (t >= span[0]) & (t < span[1])
        t, p = t[m], p[m]
    if t.size < 2:
        return None
    step = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1)
    dt = np.diff(t)
    rate = step / np.maximum(dt, 1e-9)
    return {"n": int(step.size), "max_step_m": float(step.max()),
            "p99_step_m": float(np.percentile(step, 99)),
            "max_rate_mps": float(rate.max())}


def event_audit(run, origin_ns):
    rows = list(csv.DictReader((run / "events.csv").open()))
    out = {"rows": len(rows), "sources": {}}
    by_source = {}
    for r in rows:
        by_source.setdefault(r["source"], []).append(r)
    for source, rs in by_source.items():
        accepted = sum(int(r["accepted"]) == 1 for r in rs)
        reason_counts = {}
        for r in rs:
            reason_counts[r["reason"]] = reason_counts.get(r["reason"], 0) + 1
        out["sources"][source] = {"n": len(rs), "accepted": accepted,
                                  "reason_counts": reason_counts}
    lidar = by_source.get("LIDAR", [])
    lacc = [r for r in lidar if int(r["accepted"]) == 1]
    delta = np.array([np.hypot(float(r["dx"]), float(r["dy"])) for r in lidar])
    out["lidar"] = {
        "n": len(lidar), "accepted": len(lacc),
        "rejected": len(lidar) - len(lacc),
        "hold": sum("SIM8_UNEXPLAINED_RESIDUAL" in r["reason"] for r in lidar),
        "sentinel_unverified": sum("SIM8_SENTINEL_UNVERIFIED" in r["reason"] for r in lidar),
        "c2_fail": sum(any(k in r["reason"] for k in
                           ("SIM8_CORRECTION_REJECTED", "SIM8_SIGN_ERROR",
                            "SIM8_LIMIT_RETRY_FAILED")) for r in lidar),
        "max_delta_m": float(delta.max()) if delta.size else None,
        "delta_over_0p315": int((delta > 0.315 + 1e-9).sum()) if delta.size else 0,
        "delta_over_0p05": int((delta > 0.05).sum()) if delta.size else 0,
    }
    for source, key in (("KISTLER", "kistler"), ("WHEEL", "wheel")):
        rs = by_source.get(source, [])
        fused = sum(int(r["measurement_fused"]) == 1 for r in rs)
        shadow = sum(r["reason"] == "SIM8_SHADOW_ONLY" for r in rs)
        suppressed = sum(r["reason"] in ("SIM8_SUPPRESSED", "SIM8_SUPPRESSED_WHEEL")
                         for r in rs)
        first = None
        for r in rs:
            if r["reason"] in ("SIM8_SUPPRESSED", "SIM8_SUPPRESSED_WHEEL"):
                first = int(r["event_stamp_ns"])
                break
        out[key] = {"n": len(rs), "fused": fused, "shadow": shadow,
                    "suppressed": suppressed,
                    "first_suppressed_rel_s": None if first is None
                    else (first - origin_ns) * 1e-9}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--no-gt", action="store_true",
                    help="Loop7/8 audit: no GT, report consistency only")
    a = ap.parse_args()
    if not (a.run / "COMPLETE").is_file() or (a.run / "FAILED").exists():
        raise SystemExit("run must be complete and have no FAILED marker")
    manifest = json.loads((a.run / "manifest.json").read_text())
    gt = None if a.no_gt else C.load_gt()
    state = C.load_state(a.run / "output")
    ndt = pose_rows(a.run, "/localization/ndt_pose",
                    "geometry_msgs/msg/PoseWithCovarianceStamped", True)
    seed = pose_rows(a.run, "/localization/eskf/seed_odom", "nav_msgs/msg/Odometry", True)
    origin = float(ndt[0][0])
    windows = {"all": None}
    fault = manifest.get("input_fault_manifest")
    fault_span = None
    if fault:
        fault_start = fault["first_front_lidar_header_s"] + fault["fault_start_s"]
        fault_end = fault["first_front_lidar_header_s"] + fault["fault_end_s"]
        fault_span = (fault_start, fault_end)
        windows["fault"] = fault_span
        windows["pre5"] = (fault_start - 5.0, fault_start)
        windows["post5"] = (fault_end, fault_end + 5.0)
    result = {"run": str(a.run), "origin_first_ndt_s": origin,
              "fault_window_abs_s": fault_span,
              "windows_rel_to_first_ndt_s": {
                  k: None if w is None else [w[0] - origin, w[1] - origin]
                  for k, w in windows.items()}}
    if gt:
        result["pose"] = {k: {"seed": score_pose(gt, seed, w),
                              "match": score_pose(gt, ndt, w),
                              "posterior": score_pose(gt, state, w)}
                          for k, w in windows.items()}
    else:
        # No GT: posterior vs recorded NDT separation and short-window motion.
        tp = state[0]
        pp = state[1]
        sep = np.linalg.norm(ndt[1] - np.column_stack(
            [np.interp(ndt[0], tp, pp[:, i]) for i in range(3)]), axis=1)
        result["posterior_vs_ndt"] = summarize(sep)
        result["seed_vs_ndt"] = summarize(np.linalg.norm(seed[1][:, :2] -
                                           ndt[1][:len(seed[1]), :2], axis=1)) \
            if len(seed[1]) == len(ndt[1]) else None
    result.update({"seed_jump": {k: jump_stats(seed, w) for k, w in windows.items()},
                   "posterior_jump": {k: jump_stats(state, w) for k, w in windows.items()},
                   "events": event_audit(a.run, int(round(origin * 1e9)))})
    a.out.write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
