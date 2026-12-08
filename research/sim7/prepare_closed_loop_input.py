#!/usr/bin/env python3
"""Crop raw SIM-0 topics and inject a Header-bounded Kistler speed fault."""
import argparse
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

PROFILES = {
    "sim0": ["/clock", "/tf_static", "/flyeagle/lidar_front/points",
             "/flyeagle/lidar_left/points", "/flyeagle/lidar_right/points",
             "/sensor/bosch/imu", "/sensor/kistler/measurement", "/sensor/kistler/status",
             "/vehicle/eav26_bsu/wheels_speed", "/vehicle/eav26_bsu/psa_status",
             "/flyeagle/vectornav/raw/imu", "/flyeagle/vectornav/raw/attitude",
             "/flyeagle/vectornav/raw/common", "/flyeagle/vectornav/raw/gps",
             "/flyeagle/vectornav/raw/gps2", "/flyeagle/vectornav/raw/ins"],
    "loop8": ["/clock", "/tf_static", "/tf", "/sensor/lidar_front/points",
              "/sensor/lidar_left/points", "/sensor/lidar_right/points",
              "/sensor/bosch/imu", "/sensor/kistler/measurement", "/sensor/kistler/status",
              "/vehicle/eav26_bsu/wheels_speed", "/vehicle/eav26_bsu/psa_status",
              "/vectornav/raw/imu", "/vectornav/raw/attitude", "/vectornav/raw/common",
              "/vectornav/raw/gps", "/vectornav/raw/gps2", "/vectornav/raw/ins"],
}
FRONT_LIDAR = {"sim0": "/flyeagle/lidar_front/points",
               "loop8": "/sensor/lidar_front/points"}


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--duration-s", type=float, default=110.)
    ap.add_argument("--start-s", type=float, default=0.,
                    help="crop start offset from bag start in seconds")
    ap.add_argument("--fault-start-s", type=float, required=True)
    ap.add_argument("--fault-end-s", type=float, required=True)
    ap.add_argument("--dvx", type=float, required=True)
    ap.add_argument("--profile", choices=sorted(PROFILES), default="sim0",
                    help="raw topic naming profile")
    a = ap.parse_args()
    RAW = PROFILES[a.profile]
    front_lidar = FRONT_LIDAR[a.profile]
    if a.out.exists() or a.duration_s <= 0 or a.fault_start_s < 0 or \
            a.fault_end_s <= a.fault_start_s or a.start_s < 0:
        raise SystemExit("invalid output path, duration, or fault window")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(a.source), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    if a.start_s > 0:
        reader.seek(reader.get_metadata().starting_time.nanoseconds +
                    int(a.start_s * 1e9))
    topics = {t.name: t for t in reader.get_all_topics_and_types() if t.name in RAW}
    optional = {"/clock", "/vehicle/eav26_bsu/psa_status",
                "/flyeagle/vectornav/raw/ins", "/vectornav/raw/ins"}
    missing = sorted(set(RAW) - optional - set(topics))
    if missing:
        raise SystemExit(f"source bag is missing required raw topics: {missing}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=RAW))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(a.out), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for topic in topics.values():
        writer.create_topic(topic)
    types = {name: get_message(topic.type) for name, topic in topics.items()}
    t0 = None
    lidar_header0 = None
    counts = {name: 0 for name in RAW}
    changed = 0
    end_ns = None
    ktype = types["/sensor/kistler/measurement"]
    while reader.has_next():
        topic, raw, receive_ns = reader.read_next()
        if t0 is None:
            t0 = receive_ns
            end_ns = t0 + int(a.duration_s * 1e9)
        if receive_ns >= end_ns:
            break
        if topic == front_lidar:
            msg = deserialize_message(raw, types[topic])
            h = sec(msg.header.stamp)
            if lidar_header0 is None:
                lidar_header0 = h
        elif topic == "/sensor/kistler/measurement" and a.dvx != 0.0:
            msg = deserialize_message(raw, ktype)
            h = sec(msg.header.stamp)
            if lidar_header0 is not None:
                rel = h - lidar_header0
                if a.fault_start_s <= rel < a.fault_end_s:
                    msg.velocity_raw.x += a.dvx
                    msg.velocity.x += a.dvx
                    msg.resultant_velocity_raw.x = (msg.velocity_raw.x**2 +
                                                    msg.velocity_raw.y**2)**.5
                    msg.resultant_velocity.x = (msg.velocity.x**2 + msg.velocity.y**2)**.5
                    msg.angle_raw = math.atan2(msg.velocity_raw.y, msg.velocity_raw.x)
                    msg.angle = math.atan2(msg.velocity.y, msg.velocity.x)
                    raw = serialize_message(msg)
                    changed += 1
        writer.write(topic, raw, receive_ns)
        counts[topic] += 1
    if t0 is None or lidar_header0 is None:
        raise RuntimeError("no raw clock or front lidar header found")
    manifest = {"source": str(a.source), "profile": a.profile,
                "start_s": a.start_s,
                "duration_s": a.duration_s,
                "fault": ("no injection (audit crop)" if a.dvx == 0.0 else
                          "Kistler velocity X bias; status preserved valid"),
                "fault_start_s": a.fault_start_s, "fault_end_s": a.fault_end_s,
                "dvx_mps": a.dvx, "relative_to": "first front-LiDAR Header",
                "first_front_lidar_header_s": lidar_header0,
                "gt_used_online": False, "raw_topics": RAW,
                "optional_missing_topics": sorted(optional-set(topics)),
                "counts": counts, "kistler_changed": changed}
    (a.out / "sim7_closed_loop_input.json").write_text(json.dumps(manifest, indent=2))
    if a.dvx != 0.0 and not changed:
        raise RuntimeError("fault window did not modify any Kistler measurements")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
