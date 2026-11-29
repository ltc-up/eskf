#!/usr/bin/env python3
"""Offline 6D EKF pose-smoothing ablation on recorded Loop10 inputs.

Implements the audited 6D motion, 15 delayed clones, AgedObjectQueue and NDT
covariance pre-scaling. It does not run a ROS node or feed back into NDT.
The first recorded EKF output seeds both variants; its hidden yaw-bias and
cross-covariance are unavailable, so reference fit is reported separately.
"""

import argparse
import csv
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


START_NS = 1792252424310191843
TOPIC_POSE = "/localization/ndt_pose"
TOPIC_TWIST = "/localization/twist_estimator/twist_from_ins"
TOPIC_OUTPUT = "/localization/pose_twist_fusion_filter/kinematic_state"


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def percentile(values):
    if not values:
        return None
    return {"p50": float(np.percentile(values, 50)),
            "p95": float(np.percentile(values, 95)),
            "p99": float(np.percentile(values, 99)),
            "max": float(np.max(values))}


def load_window(path, begin_s, end_s):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                            output_serialization_format="cdr"))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types()
             if item.name in (TOPIC_POSE, TOPIC_TWIST, TOPIC_OUTPUT)}
    reader.seek(START_NS + round(begin_s * 1e9))
    records = []
    while reader.has_next():
        topic, blob, received_ns = reader.read_next()
        if received_ns >= START_NS + round(end_s * 1e9):
            break
        if topic not in types:
            continue
        msg = deserialize_message(blob, types[topic])
        records.append((received_ns, topic, msg))
    return records


class DelayedEkf:
    def __init__(self, first_output, steps, ndt_r_mode):
        self.steps = steps
        self.ndt_r_mode = ndt_r_mode
        self.x = np.zeros(90)
        self.P = np.zeros((90, 90))
        o = first_output
        initial = np.array([o.pose.pose.position.x, o.pose.pose.position.y,
                            yaw(o.pose.pose.orientation), 0.0,
                            o.twist.twist.linear.x, o.twist.twist.angular.z])
        for i in range(15):
            self.x[6*i:6*i+6] = initial
        # Public Odometry covariance exposes X/Y/yaw and vx/wz blocks only.
        p = o.pose.covariance
        w = o.twist.covariance
        base = np.zeros((6, 6))
        base[np.ix_([0, 1, 2], [0, 1, 2])] = np.array(
            [[p[0], p[1], p[5]], [p[6], p[7], p[11]], [p[30], p[31], p[35]]])
        base[3, 3] = 1e-4
        base[4, 4] = w[0]
        base[4, 5] = w[5]
        base[5, 4] = w[30]
        base[5, 5] = w[35]
        for i in range(15):
            self.P[6*i:6*i+6, 6*i:6*i+6] = base
        self.delays = np.zeros(15)
        self.poses = deque()
        self.twists = deque()
        self.last_stamp = stamp_ns(o.header)
        self.pose_accepted = 0
        self.pose_rejected = 0
        self.pose_outside_history = 0
        self.pose_gate_rejected = 0
        self.pose_partial_counts = {}
        self.pose_corrections_m = []
        self.pose_corrections_yaw = []
        self.twist_accepted = 0

    def receive(self, topic, msg, record_ns):
        if topic == TOPIC_POSE:
            c = msg.pose.covariance
            # Match the source callback's six-diagonal validity test.
            if not np.isfinite([msg.pose.pose.position.x, msg.pose.pose.position.y,
                                msg.pose.pose.position.z, msg.pose.pose.orientation.w,
                                *[c[i] for i in (0, 7, 14, 21, 28, 35)]]).all():
                return
            if any(c[i] <= 1e-6 or c[i] > 15 for i in (0, 7, 14, 21, 28, 35)):
                return
            raw = np.array(c, dtype=float)
            if raw[0] >= 3.0:
                raw[[0, 7, 14]] *= 1.5
                raw[[21, 28, 35]] *= 1.2
            else:
                raw[[0, 7, 14]] *= 0.05
                raw[[21, 28, 35]] *= 0.0005
            if self.ndt_r_mode == "eskf-fixed":
                raw = np.zeros(36)
                raw[[0, 7]] = 0.25
                raw[35] = (math.pi / 180) ** 2
            key = (stamp_ns(msg.header), record_ns)
            self.poses.append((key, msg, raw, 0))
        elif topic == TOPIC_TWIST:
            self.twists.append((msg, 0))

    def predict(self, current_ns):
        dt = (current_ns - self.last_stamp) * 1e-9
        if not 0.0 < dt < 0.1:
            return
        old = self.x[:6].copy()
        phi = old[2] + old[3]
        nx = old.copy()
        nx[0] += old[4] * math.cos(phi) * dt
        nx[1] += old[4] * math.sin(phi) * dt
        nx[2] = angle(old[2] + old[5] * dt)
        A = np.eye(6)
        A[0, 2] = A[0, 3] = -old[4] * math.sin(phi) * dt
        A[1, 2] = A[1, 3] = old[4] * math.cos(phi) * dt
        A[0, 4], A[1, 4], A[2, 5] = math.cos(phi) * dt, math.sin(phi) * dt, dt
        Q = np.zeros((6, 6))
        Q[2, 2] = (0.005 * dt) ** 2
        Q[4, 4] = (10.0 * dt) ** 2
        Q[5, 5] = (5.0 * dt) ** 2
        self.x[6:] = self.x[:-6].copy()
        self.x[:6] = nx
        previous = self.P.copy()
        self.P[:6, :6] = A @ previous[:6, :6] @ A.T + Q
        self.P[:6, 6:] = A @ previous[:6, :-6]
        self.P[6:, :6] = self.P[:6, 6:].T
        self.P[6:, 6:] = previous[:-6, :-6]
        self.delays[1:] = self.delays[:-1].copy() + dt
        self.delays[0] = 0.0
        self.last_stamp = current_ns

    def delayed_block(self, header_ns, now_ns):
        target = max((now_ns - header_ns) * 1e-9, 0.0)
        if target > self.delays[-1]:
            return None
        idx = int(np.searchsorted(self.delays, target))
        if idx > 0 and idx < 15:
            prev = idx - 1
            if target - self.delays[prev] < self.delays[idx] - target:
                idx = prev
        return idx

    def update(self, y, indices, covariance):
        block = self.P[:, indices]
        S = self.P[np.ix_(indices, indices)] + covariance
        gain = np.linalg.solve(S, block.T).T
        innovation = y - self.x[indices]
        self.x += gain @ innovation
        self.P -= gain @ block.T
        self.P = 0.5 * (self.P + self.P.T)

    def update_pose(self, record):
        key, msg, covariance, age = record
        idx = self.delayed_block(stamp_ns(msg.header), self.last_stamp)
        if idx is None:
            self.pose_rejected += 1
            self.pose_outside_history += 1
            return
        indices = np.array([6*idx, 6*idx+1, 6*idx+2])
        measured_yaw = yaw(msg.pose.pose.orientation)
        measured_yaw = self.x[indices[2]] + angle(measured_yaw - self.x[indices[2]])
        y = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, measured_yaw])
        d = y - self.x[indices]
        gate_p = self.P[:3, :3]
        if not np.isfinite(d).all() or d @ np.linalg.solve(gate_p, d) > 1e8:
            self.pose_rejected += 1
            self.pose_gate_rejected += 1
            return
        R = covariance.reshape(6, 6)[np.ix_([0, 1, 5], [0, 1, 5])].copy() * self.steps
        before = self.x[:3].copy()
        self.update(y, indices, R)
        delta = self.x[:3] - before
        self.pose_corrections_m.append(float(np.linalg.norm(delta[:2])))
        self.pose_corrections_yaw.append(abs(float(delta[2])))
        self.pose_accepted += 1
        self.pose_partial_counts[key] = self.pose_partial_counts.get(key, 0) + 1

    def update_twist(self, msg):
        idx = self.delayed_block(stamp_ns(msg.header), self.last_stamp)
        if idx is None:
            return
        indices = np.array([6*idx+4, 6*idx+5])
        y = np.array([msg.twist.twist.linear.x, msg.twist.twist.angular.z])
        c = np.asarray(msg.twist.covariance)
        R = c.reshape(6, 6)[np.ix_([0, 5], [0, 5])].copy()
        if not np.isfinite(y).all() or not np.isfinite(R).all():
            return
        d = y - self.x[indices]
        gate_p = self.P[np.ix_([4, 5], [4, 5])]
        if d @ np.linalg.solve(gate_p, d) > 1e8:
            return
        self.update(y, indices, R)
        self.twist_accepted += 1

    def timer(self, current_ns):
        self.predict(current_ns)
        count = len(self.poses)
        for _ in range(count):
            key, msg, covariance, age = self.poses.popleft()
            age += 1
            if age < self.steps:
                self.poses.append((key, msg, covariance, age))
            self.update_pose((key, msg, covariance, age))
        count = len(self.twists)
        for _ in range(count):
            msg, _ = self.twists.popleft()
            self.update_twist(msg)
        return np.array([self.x[0], self.x[1], angle(self.x[2]+self.x[3]),
                         self.x[4], self.x[5]])


def analyze(rows, begin_s, end_s, settling_s):
    data = [r for r in rows if begin_s + settling_s <= r[0] < end_s]
    values = np.array([r[1:] for r in data])
    if len(values) < 3:
        return {"count": len(values)}
    p = values[:, :2]
    yaw_values = values[:, 2]
    v = values[:, 3]
    heading = np.column_stack((np.cos(yaw_values[:-1]), np.sin(yaw_values[:-1])))
    step = np.diff(p, axis=0)
    lateral = np.abs(np.sum(step * np.column_stack((-heading[:, 1], heading[:, 0])), axis=1))
    speed_consistency = np.abs(np.sum(step * heading, axis=1) / np.diff([r[0] for r in data]) - v[:-1])
    return {"count": len(data), "lateral_step_mm": percentile((lateral * 1000).tolist()),
            "speed_consistency_mps": percentile(speed_consistency.tolist()),
            "yaw_step_mrad": percentile((np.abs(np.diff(np.unwrap(yaw_values))) * 1000).tolist())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", default="/media/ltc/T7/loop10_loc")
    ap.add_argument("--begin", type=float, default=920.0)
    ap.add_argument("--end", type=float, default=945.0)
    ap.add_argument("--settling", type=float, default=5.0)
    ap.add_argument("--ndt-r-mode", choices=("callback", "eskf-fixed"), default="callback")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "ablation_925_945")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    events = load_window(args.bag, args.begin, args.end)
    initial = next((msg for _, topic, msg in events if topic == TOPIC_OUTPUT), None)
    if initial is None:
        raise RuntimeError("No original EKF output in window")
    filters = {steps: DelayedEkf(initial, steps, args.ndt_r_mode) for steps in (1, 5)}
    traces = {"steps1": [], "steps5": [], "recorded": []}
    pending = []
    first_output_record_ns = next(record_ns for record_ns, topic, _ in events
                                  if topic == TOPIC_OUTPUT)
    for received_ns, topic, msg in events:
        if topic != TOPIC_OUTPUT:
            pending.append((received_ns, topic, msg))
            continue
        if received_ns <= first_output_record_ns:
            pending.clear()
            continue
        for source_ns, source, source_msg in pending:
            for filter_ in filters.values():
                filter_.receive(source, source_msg, source_ns)
        pending.clear()
        tick_ns = stamp_ns(msg.header)
        sec = (tick_ns - START_NS) * 1e-9
        for steps, filter_ in filters.items():
            state = filter_.timer(tick_ns)
            traces[f"steps{steps}"].append((sec, *state))
        traces["recorded"].append((sec, msg.pose.pose.position.x,
                                    msg.pose.pose.position.y, yaw(msg.pose.pose.orientation),
                                    msg.twist.twist.linear.x, msg.twist.twist.angular.z))
    summary = {"window_s": [args.begin, args.end], "settling_s": args.settling,
               "ndt_r_mode": args.ndt_r_mode,
               "source_counts": {topic: sum(1 for _, current, _ in events if current == topic)
                                 for topic in (TOPIC_POSE, TOPIC_TWIST, TOPIC_OUTPUT)},
               "metrics": {name: analyze(rows, args.begin, args.end, args.settling)
                           for name, rows in traces.items()}}
    ndt_covariance = np.array([[msg.pose.covariance[0], msg.pose.covariance[7],
                                msg.pose.covariance[35]] for _, topic, msg in events
                               if topic == TOPIC_POSE])
    valid = np.isfinite(ndt_covariance).all(axis=1) & (ndt_covariance > 1e-6).all(axis=1)
    ndt_covariance = ndt_covariance[valid]
    if len(ndt_covariance):
        low = ndt_covariance[:, 0] < 3.0
        scaled = ndt_covariance.copy()
        scaled[low, :2] *= 0.05
        scaled[low, 2] *= 0.0005
        scaled[~low, :2] *= 1.5
        scaled[~low, 2] *= 1.2
        summary["ndt_input_variance_median"] = {
            "raw_x_y_yaw": np.median(ndt_covariance, axis=0).tolist(),
            "after_old_callback_x_y_yaw": np.median(scaled, axis=0).tolist(),
            "current_eskf_fixed_x_y_attitude": [0.25, 0.25, float((math.pi / 180) ** 2)]}
    for steps, filter_ in filters.items():
        summary[f"steps{steps}_fusion"] = {
            "pose_update_count": filter_.pose_accepted,
            "pose_rejected_count": filter_.pose_rejected,
            "pose_outside_history_count": filter_.pose_outside_history,
            "pose_gate_rejected_count": filter_.pose_gate_rejected,
            "pose_pending_at_window_end": len(filter_.poses),
            "twist_update_count": filter_.twist_accepted,
            "pose_partials_per_unique": percentile(list(filter_.pose_partial_counts.values())),
            "pose_partial_histogram": {str(k): sum(v == k for v in filter_.pose_partial_counts.values())
                                       for k in range(1, steps + 1)},
            "pose_correction_m": percentile(filter_.pose_corrections_m)}
    for name, rows in traces.items():
        with (args.out / f"{name}.csv").open("w", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(("bag_time_s", "x", "y", "yaw", "vx", "wz"))
            writer.writerows(rows)
    for steps in (1, 5):
        rows = np.array(traces[f"steps{steps}"])
        ref = np.array(traces["recorded"])
        if len(rows) == len(ref):
            mask = rows[:, 0] >= args.begin + args.settling
            error = np.linalg.norm(rows[mask, 1:3] - ref[mask, 1:3], axis=1)
            summary[f"steps{steps}_reference_xy_error_m"] = percentile(error.tolist())
    one, five = np.array(traces["steps1"]), np.array(traces["steps5"])
    if len(one) == len(five):
        mask = one[:, 0] >= args.begin + args.settling
        summary["steps1_vs5_xy_distance_m"] = percentile(
            np.linalg.norm(one[mask, 1:3] - five[mask, 1:3], axis=1).tolist())
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
