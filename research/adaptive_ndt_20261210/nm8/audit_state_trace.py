#!/usr/bin/env python3
"""Measure legacy status-trace time/precision against same-run state Headers.

The trace stores the ROS clock at the periodic status callback, while prediction
poses carry the estimator state's sensor Header. Pose matching is restricted to
a configurable time neighborhood and uses the known IMU-to-base lever arm;
there is no GT fitting or trajectory time-shift optimization.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def quat_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    q = np.array([qx, qy, qz, qw], dtype=float)
    q /= np.linalg.norm(q)
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def quat_angle(a: np.ndarray, b: np.ndarray) -> float:
    dot = min(1.0, abs(float(np.dot(a, b))))
    return 2.0 * math.acos(dot)


def percentile(values: list[float], p: float) -> float | None:
    return float(np.percentile(values, p)) if values else None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--states", required=True, type=Path)
    ap.add_argument("--bag", required=True, type=Path,
                    help="rosbag2 directory containing the same run's prediction topic")
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--imu-in-base", nargs=3, type=float, default=[1.465, -0.172, 0.353])
    ap.add_argument("--window-ms", type=float, default=1000.0)
    args = ap.parse_args()

    states = []
    with args.states.open(newline="") as f:
        for row in csv.DictReader(f):
            states.append({k: (int(v) if k == "stamp_ns" else float(v))
                           for k, v in row.items()})

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topic = "/localization/eskf/prediction"
    if topic not in types:
        raise RuntimeError(f"missing {topic}; topics={sorted(types)}")
    msg_type = get_message(types[topic])
    poses = []
    while reader.has_next():
        name, data, _record_ns = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, msg_type)
        h = msg.header.stamp
        stamp_ns = int(h.sec) * 1_000_000_000 + int(h.nanosec)
        p = msg.pose.position
        q = msg.pose.orientation
        poses.append((stamp_ns, np.array([p.x, p.y, p.z]),
                      np.array([q.x, q.y, q.z, q.w])))
    poses.sort(key=lambda x: x[0])
    if not poses:
        raise RuntimeError("prediction topic had no messages")

    headers = np.asarray([p[0] for p in poses], dtype=np.int64)
    records = []
    time_limit_ns = int(args.window_ms * 1e6)
    lever = np.asarray(args.imu_in_base, dtype=float)
    for s in states:
        ros_now = int(s["stamp_ns"])
        R_trace = quat_matrix(s["qx"], s["qy"], s["qz"], s["qw"])
        p_base_trace = np.array([s["px"], s["py"], s["pz"]]) - R_trace @ lever
        lo = int(np.searchsorted(headers, ros_now - time_limit_ns, side="left"))
        hi = int(np.searchsorted(headers, ros_now + time_limit_ns, side="right"))
        if lo == hi:
            continue
        candidates = []
        q_trace = np.array([s["qx"], s["qy"], s["qz"], s["qw"]])
        for stamp, p_base, q in poses[lo:hi]:
            angle = quat_angle(q_trace, q)
            distance = float(np.linalg.norm(p_base_trace - p_base))
            score = (distance / 0.05) ** 2 + (angle / math.radians(0.2)) ** 2
            candidates.append((score, stamp, distance, angle))
        assert candidates
        min_score = min(c[0] for c in candidates)
        best_pose = min(candidates, key=lambda c: c[0])
        # Repeated/static poses can match many Headers. Among candidates whose
        # pose is indistinguishable at trace serialization precision, choose
        # the nearest Header in time; preserve the pose-only best residual too.
        indistinguishable = [c for c in candidates
                             if c[2] <= best_pose[2] + 0.003 and
                             c[3] <= best_pose[3] + math.radians(0.05)]
        best = min(indistinguishable, key=lambda c: abs(c[1] - ros_now))
        _, state_stamp, position_error, attitude_error = best
        speed = float(np.linalg.norm([s["vx"], s["vy"], s["vz"]]))
        inferred_time_displacement = speed * abs(ros_now - state_stamp) * 1e-9
        records.append({
            "ros_now_ns": ros_now,
            "matched_state_stamp_ns": state_stamp,
            "dt_trace_ns": ros_now - state_stamp,
            "position_match_error_m": position_error,
            "best_pose_only_error_m": best_pose[2],
            "attitude_match_error_rad": attitude_error,
            "trace_speed_mps": speed,
            "speed_times_abs_dt_m": inferred_time_displacement,
        })

    dts_ms = [r["dt_trace_ns"] * 1e-6 for r in records]
    pos_errors = [r["position_match_error_m"] for r in records]
    time_displacements = [r["speed_times_abs_dt_m"] for r in records]
    out = {
        "source_states": str(args.states),
        "source_bag": str(args.bag),
        "state_rows": len(states),
        "matched_rows": len(records),
        "method": "nearest same-run prediction pose in fixed +/- window, scoring position and SO(3) attitude; base pose converted with configured imu_in_base; no GT alignment",
        "dt_trace_ms": {
            "p50": percentile(dts_ms, 50), "p95": percentile(dts_ms, 95),
            "p99": percentile(dts_ms, 99), "min": min(dts_ms) if dts_ms else None,
            "max": max(dts_ms) if dts_ms else None,
            "negative_count": sum(v < 0 for v in dts_ms),
            "positive_count": sum(v > 0 for v in dts_ms),
        },
        "speed_times_abs_dt_m": {
            "p50": percentile(time_displacements, 50),
            "p95": percentile(time_displacements, 95),
            "p99": percentile(time_displacements, 99),
            "max": max(time_displacements) if time_displacements else None,
            "interpretation": "kinematic scale only, not a measured trajectory evaluation error",
        },
        "same_state_pose_residual_m": {
            "p50": percentile(pos_errors, 50), "p95": percentile(pos_errors, 95),
            "max": max(pos_errors) if pos_errors else None,
        },
        "matches": records,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: v for k, v in out.items() if k != "matches"}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
