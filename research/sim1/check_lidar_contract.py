#!/usr/bin/env python3
"""Audit SIM LiDAR header spacing and staged C++ fusion extrinsics; no cloud processing."""
import argparse
import json
import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

TOPICS = [f"/flyeagle/lidar_{name}/points" for name in ("front", "left", "right")]
CHILDREN = [f"lidar_{name}" for name in ("front", "left", "right")]


def stamp(msg):
    return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("config")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    with open(args.config, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS + ["/tf_static"]))
    times = {topic: [] for topic in TOPICS}
    fields = {}
    transforms = {}
    base_to_origin = None
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        typename = "tf2_msgs/msg/TFMessage" if topic == "/tf_static" else "sensor_msgs/msg/PointCloud2"
        msg = deserialize_message(payload, get_message(typename))
        if topic == "/tf_static":
            for transform in msg.transforms:
                if transform.header.frame_id == "base_link" and transform.child_frame_id == "local_origin":
                    base_to_origin = transform.transform
                if transform.header.frame_id == "local_origin" and transform.child_frame_id in CHILDREN:
                    transforms[transform.child_frame_id] = transform.transform
            continue
        times[topic].append(stamp(msg))
        if topic not in fields:
            fields[topic] = {"frame_id": msg.header.frame_id,
                             "fields": [field.name for field in msg.fields],
                             "point_step": msg.point_step, "first_width": msg.width}
    if base_to_origin is None:
        raise RuntimeError("recorded base_link -> local_origin missing")
    base_q = base_to_origin.rotation
    base_r = Rotation.from_quat([base_q.x, base_q.y, base_q.z, base_q.w])
    base_t = base_to_origin.translation
    base_xyz = np.array([base_t.x, base_t.y, base_t.z])
    q_errors = {}
    xyz_errors = {}
    for child, entry in zip(CHILDREN, config["lidar_external"]):
        transform = transforms[child]
        quat = transform.rotation
        static = base_r * Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
        configured = Rotation.from_euler("xyz", entry[3:6], degrees=True)
        q_errors[child] = float((static * configured.inv()).magnitude() * 180 / np.pi)
        point = transform.translation
        expected = base_xyz + base_r.apply(np.array([point.x, point.y, point.z]))
        xyz_errors[child] = float(np.linalg.norm(expected - np.array(entry[:3])))
    pairs = {}
    reference = np.asarray(times[TOPICS[0]], dtype=np.int64)
    for topic in TOPICS[1:]:
        other = np.asarray(times[topic], dtype=np.int64)
        idx = np.searchsorted(other, reference)
        lo = np.clip(idx - 1, 0, len(other) - 1)
        hi = np.clip(idx, 0, len(other) - 1)
        delta = np.minimum(np.abs(reference - other[lo]), np.abs(reference - other[hi])) / 1e6
        pairs[topic] = {"nearest_header_gap_ms_p50_p95_p99_max": np.percentile(delta, [50,95,99,100]).tolist(),
                        "within_10ms": int((delta <= 10.0).sum()),
                        "reference_count": int(len(reference))}
    result = {"base_link_to_local_origin_xyz": base_xyz.tolist(),
              "base_link_to_local_origin_rotation_deg": float(base_r.magnitude() * 180 / np.pi),
              "clouds": fields, "counts": {topic: len(items) for topic, items in times.items()},
              "header_pairs": pairs, "configured_tf_rotation_error_deg": q_errors,
              "configured_tf_translation_error_m": xyz_errors}
    with open(args.output, "w", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
