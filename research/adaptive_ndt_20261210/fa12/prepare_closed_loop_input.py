#!/usr/bin/env python3
"""Create a read-only-source, topic-normalized SIM-1 replay input for FA12.

Only the original raw sensor MCAP is replayed. The single historical
initialpose payload is copied byte-for-byte from the qualified native input
archive; no historical LiDAR matches, GT, or candidate estimates are included.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


TOPIC_MAP = {
    "/clock": "/clock",
    "/initialpose3d": "/initialpose3d",
    "/sensor/bosch/imu": "/sensor/bosch/imu",
    "/sensor/kistler/measurement": "/sensor/kistler/measurement",
    "/sensor/kistler/status": "/sensor/kistler/status",
    "/vehicle/eav26_bsu/wheels_speed": "/vehicle/eav26_bsu/wheels_speed",
    "/flyeagle/vectornav/raw/imu": "/vectornav/raw/imu",
    "/flyeagle/vectornav/raw/common": "/vectornav/raw/common",
    "/flyeagle/vectornav/raw/attitude": "/vectornav/raw/attitude",
    "/flyeagle/vectornav/raw/gps": "/vectornav/raw/gps",
    "/flyeagle/vectornav/raw/gps2": "/vectornav/raw/gps2",
    "/flyeagle/lidar_front/points": "/sensor/lidar_front/points",
    "/flyeagle/lidar_left/points": "/sensor/lidar_left/points",
    "/flyeagle/lidar_right/points": "/sensor/lidar_right/points",
}


def file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw-bag", type=Path, required=True)
    ap.add_argument("--init-bag", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--stop-header-ns", type=int, required=True)
    args = ap.parse_args()
    if args.output.exists():
        raise FileExistsError(f"refusing to overwrite {args.output}")

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    init_reader = rosbag2_py.SequentialReader()
    init_reader.open(rosbag2_py.StorageOptions(uri=str(args.init_bag), storage_id="mcap"),
                     rosbag2_py.ConverterOptions("", ""))
    init_meta = {row.name: row for row in init_reader.get_all_topics_and_types()}
    if "/initialpose3d" not in init_meta:
        raise RuntimeError("qualified historical input has no /initialpose3d")
    init_class = get_message(init_meta["/initialpose3d"].type)
    init_rows = []
    while init_reader.has_next():
        topic, payload, record_ns = init_reader.read_next()
        if topic == "/initialpose3d":
            msg = deserialize_message(payload, init_class)
            header_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            init_rows.append((int(record_ns), header_ns, bytes(payload)))
    if len(init_rows) != 1:
        raise RuntimeError(f"expected one historical init event, found {len(init_rows)}")
    init_record_ns, init_header_ns, init_payload = init_rows[0]
    if abs(init_record_ns - init_header_ns) > 5_000_000:
        raise RuntimeError("historical initialization record/Header mismatch exceeds 5 ms")
    if args.stop_header_ns <= init_header_ns:
        raise RuntimeError("requested replay end does not follow initialization")

    raw_reader = rosbag2_py.SequentialReader()
    raw_reader.open(rosbag2_py.StorageOptions(uri=str(args.raw_bag), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
    raw_meta = {row.name: row for row in raw_reader.get_all_topics_and_types()}
    missing = sorted(set(TOPIC_MAP) - {"/initialpose3d"} - set(raw_meta))
    if missing:
        raise RuntimeError(f"raw bag lacks required topic identities: {missing}")
    source_names = [name for name in TOPIC_MAP if name != "/initialpose3d"]
    raw_reader.set_filter(rosbag2_py.StorageFilter(topics=source_names))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.output), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    topic_id = 1
    for source_name in source_names:
        meta = raw_meta[source_name]
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=topic_id, name=TOPIC_MAP[source_name], type=meta.type,
            serialization_format=meta.serialization_format,
            offered_qos_profiles=getattr(meta, "offered_qos_profiles", [])))
        topic_id += 1
    init_topic = init_meta["/initialpose3d"]
    writer.create_topic(rosbag2_py.TopicMetadata(
        id=topic_id, name="/initialpose3d", type=init_topic.type,
        serialization_format=init_topic.serialization_format,
        offered_qos_profiles=getattr(init_topic, "offered_qos_profiles", [])))

    counts = {TOPIC_MAP[name]: 0 for name in source_names}
    hashes = {TOPIC_MAP[name]: hashlib.sha256() for name in source_names}
    init_written = False
    first_record_ns = None
    last_record_ns = None
    while raw_reader.has_next():
        source_name, payload, record_ns = raw_reader.read_next()
        record_ns = int(record_ns)
        if record_ns > args.stop_header_ns:
            continue
        if not init_written and record_ns >= init_record_ns:
            writer.write("/initialpose3d", init_payload, init_record_ns)
            init_written = True
            first_record_ns = init_record_ns if first_record_ns is None else first_record_ns
            last_record_ns = init_record_ns
        target_name = TOPIC_MAP[source_name]
        writer.write(target_name, payload, record_ns)
        raw = bytes(payload)
        hashes[target_name].update(len(raw).to_bytes(8, "little"))
        hashes[target_name].update(raw)
        counts[target_name] += 1
        first_record_ns = record_ns if first_record_ns is None else first_record_ns
        last_record_ns = record_ns
    if not init_written:
        writer.write("/initialpose3d", init_payload, init_record_ns)
        first_record_ns = init_record_ns if first_record_ns is None else first_record_ns
        last_record_ns = init_record_ns
    del writer

    manifest = {
        "status": "PREPARED",
        "source_raw_bag": str(args.raw_bag), "source_raw_sha256": file_sha256(args.raw_bag),
        "initialization_source_bag": str(args.init_bag), "initialization_source_sha256": file_sha256(args.init_bag),
        "derived_bag": str(args.output), "derived_bag_sha256": None,
        "initialpose_header_ns": init_header_ns, "initialpose_source_record_ns": init_record_ns,
        "initialpose_payload_sha256": hashlib.sha256(init_payload).hexdigest(),
        "initialpose_payload_unchanged": True,
        "stop_header_ns": args.stop_header_ns,
        "selected_first_record_ns": first_record_ns, "selected_last_record_ns": last_record_ns,
        "topic_aliases_only": True,
        "topic_map": TOPIC_MAP,
        "excluded_topics": ["/flyeagle/ground_truth", "/map/points", "/localization/lidar_match"],
        "raw_topic_counts": counts,
        "raw_payload_sha256_by_output_topic": {topic: value.hexdigest() for topic, value in hashes.items()},
        "note": "Raw CDR payloads and Headers are unchanged. Topic aliases map recorded SIM-0 names to the established production input names. GT, map points and prior lidar matches are excluded from playback.",
    }
    (args.output.parent / "input_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
