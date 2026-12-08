#!/usr/bin/env python3
"""Score NDT seed/match branches and final ESKF output against SIM-0 GT."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim6b"))
import sim6b_common as C


def pose_rows(run, topic, type_name, nested):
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
    return {"n": int(x.size), "rmse": float(np.sqrt(np.mean(x*x))),
            "p95_abs": float(np.percentile(abs(x), 95)),
            "p99_abs": float(np.percentile(abs(x), 99)),
            "max_abs": float(np.max(abs(x)))}


def score_pose(gt, pose, span):
    t, p, q = pose
    valid = (t >= gt["t"][0]) & (t <= gt["t"][-1])
    t, p = t[valid], p[valid]
    q = q[valid]
    if span:
        valid = (t >= span[0]) & (t < span[1])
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
    yaw = (yaw + np.pi) % (2*np.pi) - np.pi
    return {"xy": summarize(np.linalg.norm(d[:, :2], axis=1)),
            "longitudinal": summarize(np.sum(d[:, :2] * tangent, axis=1)),
            "lateral": summarize(np.sum(d[:, :2] * normal, axis=1)),
            "yaw_deg": summarize(np.degrees(yaw))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, type=Path)
    ap.add_argument("--start-s", type=float, default=None)
    ap.add_argument("--end-s", type=float, default=None)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if not (a.run / "COMPLETE").is_file() or (a.run / "INVALID.txt").exists():
        raise SystemExit("run must be complete and have no INVALID marker")
    gt = C.load_gt()
    state = C.load_state(a.run / "output")
    match = pose_rows(a.run, "/localization/ndt_pose",
                      "geometry_msgs/msg/PoseWithCovarianceStamped", True)
    seed = pose_rows(a.run, "/localization/eskf/seed_odom", "nav_msgs/msg/Odometry", True)
    lidar_t = match[0]
    origin = float(lidar_t[0])
    span = None
    if a.start_s is not None or a.end_s is not None:
        if a.start_s is None or a.end_s is None or a.end_s <= a.start_s:
            raise SystemExit("provide a valid --start-s and --end-s pair")
        span = (origin + a.start_s, origin + a.end_s)
    result = {"run": str(a.run), "origin_lidar_match_header_s": origin,
              "window_from_first_match_s": [a.start_s, a.end_s],
              "window": {"seed": score_pose(gt, seed, span),
                         "match": score_pose(gt, match, span),
                         "posterior": score_pose(gt, state, span)},
              "all": {"seed": score_pose(gt, seed, None),
                      "match": score_pose(gt, match, None),
                      "posterior": score_pose(gt, state, None)}}
    a.out.write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
