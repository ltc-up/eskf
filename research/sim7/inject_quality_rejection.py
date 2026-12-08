#!/usr/bin/env python3
"""Inject an ESKF quality-gate rejection while preserving the recorded LiDAR pose.

This is a backend mechanism simulation. It changes only the declared fitness
field for LiDAR messages in a Header-time interval; it does not reproduce a
map mismatch, an NDT local minimum, or map_1013.
"""
import argparse
from pathlib import Path

import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

LIDAR_TOPIC = "/localization/lidar_match"


def stamp_of(msg):
    s = msg.pose.header.stamp
    return s.sec + s.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", type=Path, required=True,
                    help="Input rosbag2 directory; read only")
    ap.add_argument("--out", type=Path, required=True,
                    help="New output rosbag2 directory; must not exist")
    ap.add_argument("--start-s", type=float, required=True,
                    help="Interval start relative to first LiDAR Header")
    ap.add_argument("--end-s", type=float, required=True,
                    help="Exclusive interval end relative to first LiDAR Header")
    ap.add_argument("--fitness", type=float, default=12.0,
                    help="Injected MSE; must exceed the configured suspect threshold")
    ap.add_argument("--backend", default="ndt_omp")
    args = ap.parse_args()
    if args.out.exists():
        raise SystemExit(f"refuse overwrite: {args.out}")
    if not args.source.is_dir() or not (args.source / "metadata.yaml").is_file():
        raise SystemExit(f"input bag not found: {args.source}")
    if not (0.0 <= args.start_s < args.end_s) or args.fitness < 10.0:
        raise SystemExit("require 0 <= start < end and fitness >= 10 m^2")

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.source), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if LIDAR_TOPIC not in topic_types:
        raise SystemExit(f"missing topic: {LIDAR_TOPIC}")
    msg_type = get_message(topic_types[LIDAR_TOPIC])
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.out), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    for topic in reader.get_all_topics_and_types():
        writer.create_topic(topic)

    first_lidar = None
    n_lidar = n_rejected = 0
    while reader.has_next():
        topic, raw, bag_time = reader.read_next()
        if topic == LIDAR_TOPIC:
            msg = deserialize_message(raw, msg_type)
            stamp = stamp_of(msg)
            if first_lidar is None:
                first_lidar = stamp
            rel = stamp - first_lidar
            n_lidar += 1
            if args.start_s <= rel < args.end_s:
                if msg.backend != args.backend:
                    raise RuntimeError(
                        f"unexpected backend at {rel:.3f}s: {msg.backend!r}; "
                        f"expected {args.backend!r}")
                msg.fitness_available = True
                msg.fitness = args.fitness
                raw = serialize_message(msg)
                n_rejected += 1
        writer.write(topic, raw, bag_time)

    # Force rosbag2 metadata finalization before writing our sidecar manifest.
    del writer
    manifest = {
        "experiment": "SIM-7A quality-gate mechanism simulation",
        "source": str(args.source),
        "topic": LIDAR_TOPIC,
        "window_s_from_first_lidar_header": [args.start_s, args.end_s],
        "injected_fitness_m2": args.fitness,
        "backend": args.backend,
        "lidar_messages": n_lidar,
        "quality_rejected_messages": n_rejected,
        "changed_fields": ["fitness_available", "fitness"],
        "preserved": ["pose", "header", "matcher_valid", "converged", "all other events"],
        "interpretation_limit": (
            "Mechanism simulation only; not a map_1013/map mismatch, NDT wrong basin, "
            "or real front-end recovery reproduction."),
    }
    (args.out / "sim7_quality_manifest.yaml").write_text(
        yaml.safe_dump(manifest, sort_keys=False))
    print(yaml.safe_dump(manifest, sort_keys=False))


if __name__ == "__main__":
    main()
