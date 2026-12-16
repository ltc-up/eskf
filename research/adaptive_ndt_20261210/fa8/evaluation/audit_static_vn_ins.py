#!/usr/bin/env python3
"""Align raw VectorNav INS antenna position to static SIM-0 events and GT."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp


def read_gt(path: Path):
    rows = list(csv.DictReader(path.open(newline="")))
    t = np.asarray([int(r["header_ns"]) for r in rows], dtype=np.int64)
    p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
    q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    order = np.argsort(t)
    return t[order], p[order], q[order]


def interpolate(t, p, q, query):
    hi = min(int(np.searchsorted(t, query)), len(t) - 1)
    lo = max(0, hi - 1)
    alpha = 0.0 if hi == lo else (query - t[lo]) / (t[hi] - t[lo])
    pos = p[lo] * (1-alpha) + p[hi] * alpha
    rot = (Rotation.from_quat(q[lo]) if hi == lo else
           Slerp(t[[lo, hi]].astype(float), Rotation.from_quat(q[[lo, hi]]))(
               np.asarray([float(query)]))[0])
    return pos, rot


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--init-header-ns", type=int, default=1796629149193363904)
    ap.add_argument("--scan-header-ns", type=int, default=1796629150368613120)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    topics = {x.name: x.type for x in reader.get_all_topics_and_types()}
    ins_topic, tf_topic = "/flyeagle/a2rl/vn/ins", "/tf_static"
    if ins_topic not in topics or tf_topic not in topics:
        raise RuntimeError("raw VectorNav INS or static TF is absent from the source bag")
    ins_cls, tf_cls = get_message(topics[ins_topic]), get_message(topics[tf_topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ins_topic, tf_topic]))
    ins_rows, tf_edges = [], {}
    queries = (args.init_header_ns, args.scan_header_ns)
    while reader.has_next():
        topic, blob, record_ns = reader.read_next()
        msg = deserialize_message(blob, ins_cls if topic == ins_topic else tf_cls)
        if topic == tf_topic:
            for tf in msg.transforms:
                tr, ro = tf.transform.translation, tf.transform.rotation
                tf_edges[(tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/"))] = (
                    np.asarray([tr.x, tr.y, tr.z]), Rotation.from_quat([ro.x, ro.y, ro.z, ro.w]))
            continue
        stamp_ns = int(msg.timestamp.nanoseconds)  # VectornavIns has no std_msgs/Header.
        if min(abs(stamp_ns-q) for q in queries) > 100_000_000:
            continue
        pos = msg.position_enu_ins
        vel = msg.velocity_body_ins
        ang = msg.orientation_ypr
        ins_rows.append({"stamp_ns": stamp_ns, "record_ns": int(record_ns),
                         "position": [pos.x, pos.y, pos.z],
                         "rpy": [ang.x, ang.y, ang.z],
                         "velocity_body": [vel.x, vel.y, vel.z],
                         "status": bool(msg.ins_status),
                         "pos_stddev": float(msg.pos_stddev_ins)})
    # Resolve the recorded base_link -> local_origin -> vectornav_ant1 chain.
    try:
        p1, r1 = tf_edges[("base_link", "local_origin")]
        p2, r2 = tf_edges[("local_origin", "vectornav_ant1")]
    except KeyError as exc:
        raise RuntimeError(f"required VectorNav TF edge missing: {exc}") from exc
    p_base_ant = p1 + r1.apply(p2)
    r_base_ant = r1 * r2
    rows = sorted(ins_rows, key=lambda r: r["stamp_ns"])
    it = np.asarray([r["stamp_ns"] for r in rows], dtype=np.int64)
    ip = np.asarray([r["position"] for r in rows], dtype=float)
    ir = Rotation.from_euler("xyz", [r["rpy"] for r in rows])
    gt_t, gt_p, gt_q = read_gt(args.gt)
    output = []
    for label, query in (("initialpose_header", args.init_header_ns),
                         ("first_ndt_scan_header", args.scan_header_ns)):
        hi = min(int(np.searchsorted(it, query)), len(it)-1)
        lo = max(0, hi-1)
        alpha = 0.0 if hi == lo else (query-it[lo])/(it[hi]-it[lo])
        sensor_pos = ip[lo]*(1-alpha)+ip[hi]*alpha
        sensor_rot = (ir[lo] if lo == hi else Slerp(it[[lo, hi]].astype(float), ir[[lo, hi]])(
            np.asarray([float(query)]))[0])
        gt_pos, gt_rot = interpolate(gt_t, gt_p, gt_q, query)
        # p_sensor = p_base + R_base * p_base_sensor; q_sensor=q_base*q_base_sensor.
        base_rot = sensor_rot * r_base_ant.inv()
        base_pos = sensor_pos - base_rot.apply(p_base_ant)
        delta = base_pos - gt_pos
        fwd = gt_rot.apply([1., 0., 0.]); fwd[2] = 0; fwd /= np.linalg.norm(fwd)
        left = np.asarray([-fwd[1], fwd[0], 0.])
        yaw_delta = (gt_rot.inv() * base_rot).as_euler("xyz")[2]
        output.append({"event": label, "query_header_ns": query,
            "ins_time_before_ns": int(it[lo]), "ins_time_after_ns": int(it[hi]),
            "record_time_before_ns": rows[lo]["record_ns"], "record_time_after_ns": rows[hi]["record_ns"],
            "ins_status": rows[lo]["status"] and rows[hi]["status"],
            "raw_antenna_enu_m": sensor_pos.tolist(), "antenna_rpy_rad": sensor_rot.as_euler("xyz").tolist(),
            "base_to_antenna_xyz_m": p_base_ant.tolist(), "base_to_antenna_qxyzw": r_base_ant.as_quat().tolist(),
            "derived_base_link_enu_m": base_pos.tolist(), "gt_base_link_enu_m": gt_pos.tolist(),
            "delta_xyz_m": delta.tolist(), "delta_xy_m": float(np.linalg.norm(delta[:2])),
            "delta_lateral_m": float(delta @ left), "delta_longitudinal_m": float(delta @ fwd),
            "delta_yaw_deg": float(np.rad2deg(yaw_delta))})
    result = {"source_bag": str(args.bag), "topic": ins_topic,
        "message_type": topics[ins_topic], "timestamp_contract": "VectornavIns.timestamp.nanoseconds (no ROS Header)",
        "reference_point": "vectornav_ant1; transformed via recorded /tf_static",
        "gt_is_independent_physical_reference": False,
        "limitation": "SIM-0 INS and GT may share simulator truth generation; agreement is internal frame/time consistency, not independent accuracy certification.",
        "tf_edges": {"base_link_to_local_origin_xyz_m": p1.tolist(),
                     "local_origin_to_vectornav_ant1_xyz_m": p2.tolist()}, "queries": output}
    (args.output / "raw_vn_ins_static_event.json").write_text(json.dumps(result, indent=2)+"\n")
    with (args.output / "raw_vn_ins_static_event.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(output[0])); w.writeheader(); w.writerows(output)
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
