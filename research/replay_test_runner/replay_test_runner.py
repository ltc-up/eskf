#!/usr/bin/env python3
"""Deterministic ROS 2 replay with a native ESKF initialization barrier.

Sensor and initialization messages come only from the configured bag. The
player starts paused, advances through the exact record-time sequence to the
initialization event, and remains paused until the production state machine
reports initialized. The same player then continues to EOF. No Header or
production freshness/state-machine rule is modified.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import re
import signal
import shlex
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import yaml


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def stamp_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_ns_from_mapping(stamp: dict[str, Any]) -> int:
    return int(stamp.get("sec", -1)) * 1_000_000_000 + int(stamp.get("nanosec", -1))


def preinit_history_end(mode: str, delivery_index: int | None, accepted_index: int) -> int:
    """Exclusive row bound for proving the history available when init was delivered."""
    if mode == "topic_pub":
        if delivery_index is None:
            raise RuntimeError("topic_pub initialization has no recorded delivery event")
        return delivery_index + 1
    return accepted_index + 1


def topic_pub_delivery_index(rows: list[tuple[int, str, int | None]], pose_header_ns: int) -> int:
    """Conservative event index when the bag player clock first reaches a pinned pose Header."""
    for index, (record_ns, _topic, _header_ns) in enumerate(rows):
        if record_ns >= pose_header_ns:
            return index
    raise RuntimeError("topic_pub pose Header is beyond the selected playback event window")


def check_topic_pub_warmup_bound(rows: list[tuple[int, str, int | None]],
                                 pose_header_ns: int, max_warmup_ns: int) -> int:
    """Reject a source pose that native pre-roll cannot reach within its bound."""
    index = topic_pub_delivery_index(rows, pose_header_ns)
    elapsed_ns = rows[index][0] - rows[0][0]
    if elapsed_ns > max_warmup_ns:
        raise RuntimeError(f"topic_pub pose occurs after native max_warmup_ns: "
                           f"elapsed_ns={elapsed_ns}, max_warmup_ns={max_warmup_ns}")
    return index


def topic_pub_burst_count(index: int, delivery_index: int, batch_size: int) -> int:
    """Batch only events strictly before the clock can reach the source pose."""
    if batch_size < 1:
        raise ValueError("pre_roll_batch_size must be positive")
    return min(batch_size, max(0, delivery_index - index))


def checked_player_start_offset_ns(config: dict[str, Any], bag: Path) -> int:
    """Pin a SQLite player seek to the audited record-window boundary."""
    offset_ns = int(config.get("player_start_offset_ns", 0))
    if offset_ns < 0:
        raise RuntimeError("player_start_offset_ns must be nonnegative")
    if offset_ns:
        import sqlite3
        if config.get("storage_id") != "sqlite3" or bag.suffix != ".db3":
            raise RuntimeError("player start offset currently requires a SQLite db3 bag")
        with sqlite3.connect(f"file:{bag}?mode=ro", uri=True) as db:
            bag_start_ns = int(db.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0])
        if bag_start_ns + offset_ns != int(config["record_window_start_ns"]):
            raise RuntimeError("player start offset does not equal audited record-window start")
    return offset_ns


def sensor_count_mismatches(expected: dict[str, int], actual: dict[str, int],
                            mapping: dict[str, str], tolerance: dict[str, int] | None = None
                            ) -> dict[str, dict[str, Any]]:
    """Report callback shortfalls outside the declared pre-init allowance."""
    tolerance = tolerance or {}
    result = {}
    for topic, count in expected.items():
        if topic not in mapping:
            continue
        observed = int(actual.get(topic, 0))
        allowed = int(tolerance.get(topic, 0))
        if allowed < 0 or observed < max(0, count - allowed) or observed > count:
            result[topic] = {"expected": count, "actual": observed,
                             "source": mapping[topic], "allowed_shortfall": allowed}
    return result


def qos_label(value: Any, category: str) -> str:
    labels = {
        "reliability": {1: "RELIABLE", 2: "BEST_EFFORT"},
        "durability": {1: "TRANSIENT_LOCAL", 2: "VOLATILE"},
        "history": {1: "KEEP_LAST", 2: "KEEP_ALL"},
    }
    try:
        return labels[category].get(int(value), f"UNKNOWN_{value}")
    except (TypeError, ValueError):
        return str(value).upper()


def header_for(topic: str, message: Any, path: str = "header") -> Any:
    value = message
    try:
        for component in path.split("."):
            value = getattr(value, component)
    except AttributeError as exc:
        raise ValueError(f"configured Header path {path!r} is invalid for {topic}") from exc
    if not hasattr(value, "stamp") or not hasattr(value, "frame_id"):
        raise ValueError(f"configured Header path {path!r} is invalid for {topic}")
    return value


def _bag_sha256(bag: Path) -> str:
    if bag.is_file():
        return sha256(bag)
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text())
    info = metadata["rosbag2_bagfile_information"]
    files = [bag / (row["path"] if isinstance(row, dict) else row)
             for row in info["relative_file_paths"]]
    h = hashlib.sha256()
    for path in files:
        h.update(path.name.encode())
        h.update(bytes.fromhex(sha256(path)))
    return h.hexdigest()


def _payload_fingerprints(bag: Path, topics: list[str], storage_id: str,
                          record_start_ns: int | None = None,
                          record_end_ns: int | None = None) -> dict[str, dict[str, Any]]:
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    accum = {topic: hashlib.sha256() for topic in topics}
    counts = {topic: 0 for topic in topics}
    while reader.has_next():
        topic, payload, record_ns = reader.read_next()
        if (record_start_ns is not None and int(record_ns) < record_start_ns) or \
                (record_end_ns is not None and int(record_ns) > record_end_ns):
            continue
        raw = bytes(payload)
        accum[topic].update(len(raw).to_bytes(8, "little"))
        accum[topic].update(raw)
        counts[topic] += 1
    return {topic: {"count": counts[topic], "sha256": accum[topic].hexdigest()} for topic in topics}


def _window_bounds(config: dict[str, Any], init_record_ns: int) -> tuple[int, int]:
    warmup = int(config["pre_init_warmup_ns"])
    after = int(config["event_window_after_init_ns"])
    if warmup <= 0 or after <= 0:
        raise RuntimeError("pre_init_warmup_ns and event_window_after_init_ns must be positive")
    return init_record_ns - warmup, init_record_ns + after


def _check_header_history(config: dict[str, Any], init_header_ns: int,
                          histories: dict[str, list[int]]) -> dict[str, Any]:
    limits = config["initialization"].get("sensor_header_max_age_ns", {})
    default_max_age = config["initialization"].get("max_sensor_header_age_ns")
    report = {}
    for topic in config["required_sensor_topics"]:
        if topic in config.get("headerless_sensor_topics", []):
            continue
        stamps = histories.get(topic, [])
        max_age = limits.get(topic, default_max_age)
        if max_age is None:
            raise RuntimeError(f"no production Header freshness limit configured for required topic {topic}")
        max_age = int(max_age)
        eligible = [stamp for stamp in stamps if stamp <= init_header_ns]
        nearest = max(eligible) if eligible else None
        report[topic] = {"history_count": len(stamps), "eligible_history_count": len(eligible),
                         "nearest_preceding_header_ns": nearest,
                         "nearest_age_ns": init_header_ns - nearest if nearest is not None else None}
        if nearest is None:
            raise RuntimeError(f"no preceding sensor Header for {topic}: {report[topic]}")
        if init_header_ns - nearest > max_age:
            raise RuntimeError(f"sensor Header is stale for {topic}: {report[topic]}; max_age_ns={max_age}")
    return report


def _check_qos_compatible(offered: dict[str, str], requested: dict[str, str], topic: str) -> None:
    if requested["reliability"] == "RELIABLE" and offered["reliability"] != "RELIABLE":
        raise RuntimeError(f"publisher/subscriber reliability incompatible on {topic}: {offered}, {requested}")
    if requested["durability"] == "TRANSIENT_LOCAL" and offered["durability"] != "TRANSIENT_LOCAL":
        raise RuntimeError(f"publisher/subscriber durability incompatible on {topic}: {offered}, {requested}")


def _qos_checked_topics(config: dict[str, Any]) -> list[str]:
    init_topic = config["initialization"]["topic"]
    internal_topics = config.get("internal_topic_checks", {})
    return [topic for topic in config["subscription_topics"]
            if topic != init_topic and topic not in internal_topics]


def _required_stack_nodes(config: dict[str, Any]) -> set[str]:
    """Normalize explicit non-target nodes that must finish construction pre-playback."""
    return {str(name).rstrip("/") for name in config.get("expected_stack_nodes", [])}


def _runtime_endpoint_nodes(config: dict[str, Any]) -> set[str]:
    """Nodes consuming bag inputs or providing the declared internal interfaces."""
    inputs = config.get("runtime_contract", {}).get("input_subscribers", {})
    nodes = set(inputs.values())
    for interface in config.get("internal_topic_checks", {}).values():
        nodes.update(interface[key] for key in ("publisher", "subscriber"))
    if config.get("initialization", {}).get("mode") == "topic_pub":
        init_topic = config["initialization"]["topic"]
        nodes.discard(config["internal_topic_checks"].get(init_topic, {}).get("publisher"))
    return nodes


def _read_bag(config: dict[str, Any]) -> dict[str, Any]:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    bag = Path(config["bag_path"]).resolve()
    if not bag.exists():
        raise RuntimeError(f"bag does not exist: {bag}")
    checked_player_start_offset_ns(config, bag)
    topics = list(config["topics"])
    init_topic = config["initialization"]["topic"]
    clock_topic = config.get("clock_topic", "/clock")
    contract = config.get("runtime_contract", {})
    init_mode = config["initialization"].get("mode", "bag")
    native_init = init_mode in {"native", "topic_pub"}
    topic_pub_init = init_mode == "topic_pub"
    generated_clock = contract.get("clock_source", "recorded") == "rosbag_player"
    if generated_clock and (contract.get("domain") != "real_vehicle" or not native_init):
        raise RuntimeError("rosbag_player clock is restricted to real-vehicle native initialization")
    if not generated_clock and clock_topic not in topics:
        raise RuntimeError("playback must include the single recorded /clock source")
    if not native_init and init_topic not in topics:
        raise RuntimeError("initialization topic must be selected from the input bag")

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=config.get("storage_id", "mcap")),
                rosbag2_py.ConverterOptions("", ""))
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    missing = sorted(set(topics + ([] if generated_clock else [clock_topic])) - set(topic_types))
    if missing:
        raise RuntimeError(f"bag lacks required topics: {missing}")
    if not native_init:
        init_type = config["initialization"].get("type", topic_types[init_topic])
        if init_type != topic_types[init_topic]:
            raise RuntimeError(f"initialization type mismatch: config={init_type}, bag={topic_types[init_topic]}")

    init_class = None if native_init else get_message(init_type)
    clock_class = None if generated_clock else get_message(topic_types[clock_topic])
    required_topics = list(config.get("required_sensor_topics", []))
    header_topics = set(required_topics) - set(config.get("headerless_sensor_topics", []))
    header_classes = {topic: get_message(topic_types[topic]) for topic in header_topics if topic in topic_types}
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    rows: list[tuple[int, str, int | None]] = []
    clock_rows: list[tuple[int, int]] = []
    init_events: list[dict[str, Any]] = []
    last_record = -1
    max_clock_record_delta = 0
    while reader.has_next():
        topic, payload, record_ns = reader.read_next()
        record_ns = int(record_ns)
        if record_ns < last_record:
            raise RuntimeError("selected bag events are not monotone in MCAP record time")
        last_record = record_ns
        if not generated_clock and topic == clock_topic:
            msg = deserialize_message(payload, clock_class)
            clock_ns = stamp_ns(msg.clock)
            if clock_rows and clock_ns < clock_rows[-1][1]:
                raise RuntimeError("recorded /clock payload moves backwards")
            clock_rows.append((record_ns, clock_ns))
            max_clock_record_delta = max(max_clock_record_delta, abs(record_ns - clock_ns))
            rows.append((record_ns, topic, clock_ns))
            continue
        header_ns = None
        if not native_init and topic == init_topic:
            msg = deserialize_message(payload, init_class)
            header = header_for(topic, msg, config["initialization"].get("header_path", "header"))
            header_ns = stamp_ns(header.stamp)
            init_events.append({
                "header_ns": header_ns,
                "record_ns": record_ns,
                "frame_id": header.frame_id,
                "payload_sha256": hashlib.sha256(bytes(payload)).hexdigest(),
            })
        elif topic in header_classes:
            msg = deserialize_message(payload, header_classes[topic])
            header_ns = stamp_ns(header_for(topic, msg).stamp)
        rows.append((record_ns, topic, header_ns))

    if native_init:
        init = {"mode": init_mode, "topic": init_topic, "header_ns": None, "record_ns": None,
                "frame_id": None, "payload_sha256": None}
        if clock_rows:
            raise RuntimeError("native real-vehicle mode must use the configured rosbag_player clock")
        if "record_window_start_ns" not in config or "record_window_end_ns" not in config:
            raise RuntimeError("native initialization needs explicit record-window bounds")
        window_start_ns = int(config["record_window_start_ns"])
        window_end_ns = int(config["record_window_end_ns"])
        init_index = None
        if topic_pub_init:
            gate = config["native_initialization"]
            source_topic = gate["source_topic"]
            target_header_ns = int(gate["pose_header_ns"])
            reader_pose = rosbag2_py.SequentialReader()
            reader_pose.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=config.get("storage_id", "mcap")),
                             rosbag2_py.ConverterOptions("", ""))
            source_types = {item.name: item.type for item in reader_pose.get_all_topics_and_types()}
            if source_topic not in source_types:
                raise RuntimeError(f"initialization source topic is missing from bag: {source_topic}")
            if source_types[source_topic] != "geometry_msgs/msg/PoseWithCovarianceStamped":
                raise RuntimeError(f"initialization source topic has unexpected type: {source_types[source_topic]}")
            reader_pose.set_filter(rosbag2_py.StorageFilter(topics=[source_topic]))
            pose_type = get_message("geometry_msgs/msg/PoseWithCovarianceStamped")
            matches = []
            while reader_pose.has_next():
                pose_name, pose_payload, pose_record_ns = reader_pose.read_next()
                pose_msg = deserialize_message(pose_payload, pose_type)
                if stamp_ns(pose_msg.header.stamp) == target_header_ns:
                    p, q = pose_msg.pose.pose.position, pose_msg.pose.pose.orientation
                    observed = {"header": {"stamp": {"sec": int(pose_msg.header.stamp.sec),
                                                        "nanosec": int(pose_msg.header.stamp.nanosec)},
                                            "frame_id": pose_msg.header.frame_id},
                                "pose": {"pose": {"position": {"x": p.x, "y": p.y, "z": p.z},
                                                   "orientation": {"x": q.x, "y": q.y,
                                                                   "z": q.z, "w": q.w}},
                                         "covariance": list(pose_msg.pose.covariance)}}
                    matches.append((observed, int(pose_record_ns), hashlib.sha256(bytes(pose_payload)).hexdigest()))
            if len(matches) != 1:
                raise RuntimeError(f"expected one source EKF pose at Header {target_header_ns}, found {len(matches)}")
            observed, source_record_ns, source_payload_hash = matches[0]
            if observed != gate["pose_message"]:
                raise RuntimeError("configured topic_pub pose differs from the exact source EKF bag message")
            if source_payload_hash != gate.get("source_payload_sha256"):
                raise RuntimeError("source EKF pose CDR hash differs from runtime_contract")
            if observed["header"]["frame_id"] != config["initialization"].get("frame_id", "map"):
                raise RuntimeError("source EKF initialization frame violates the configured frame contract")
            source_delay_ns = int(source_record_ns) - target_header_ns
            if abs(source_delay_ns) > int(config["initialization"].get("max_delivery_delay_ns", 20_000_000)):
                raise RuntimeError(f"source EKF pose record/Header delay violates the configured limit: "
                                   f"{source_delay_ns} ns")
            init.update({"header_ns": target_header_ns, "record_ns": source_record_ns,
                         "frame_id": observed["header"]["frame_id"],
                         "payload_sha256": source_payload_hash,
                         "source_topic": source_topic, "source_record_ns": source_record_ns,
                         "source_record_header_delta_ns": source_delay_ns})
            if not window_start_ns <= source_record_ns <= window_end_ns:
                raise RuntimeError("source EKF initialization record is outside the selected playback window")
    else:
        if len(init_events) != 1:
            raise RuntimeError(f"expected exactly one initialization event in bag, found {len(init_events)}")
        init = init_events[0]
        if init["frame_id"] != config["initialization"].get("frame_id", "map"):
            raise RuntimeError(f"initialization frame_id={init['frame_id']!r} violates configured frame contract")
        if abs(init["record_ns"] - init["header_ns"]) > int(
                config["initialization"].get("max_record_header_delta_ns", 5_000_000)):
            raise RuntimeError("initialization MCAP record time and unchanged Header time are misaligned")
        if not clock_rows:
            raise RuntimeError("bag contains no recorded /clock source to qualify against")
        if max_clock_record_delta > int(config.get("max_clock_record_delta_ns", 5_000_000)):
            raise RuntimeError("recorded /clock payload differs from its MCAP record timeline")
        window_start_ns, window_end_ns = _window_bounds(config, init["record_ns"])
    window_start_ns = int(config.get("record_window_start_ns", window_start_ns))
    window_end_ns = int(config.get("record_window_end_ns", window_end_ns))
    rows = [row for row in rows if window_start_ns <= row[0] <= window_end_ns]
    clock_rows = [row for row in clock_rows if window_start_ns <= row[0] <= window_end_ns]
    if not rows or (not generated_clock and not clock_rows):
        raise RuntimeError("selected input window has no events or clock samples")

    if not native_init:
        init_index = next(i for i, row in enumerate(rows)
                          if row[0] == init["record_ns"] and row[1] == init_topic)
    before_counts = {topic: 0 for topic in required_topics}
    total_counts = {topic: 0 for topic in config.get("diagnostic_source_map", {})}
    selected_topic_counts = {topic: 0 for topic in topics}
    if not set(total_counts).issubset(topics):
        raise RuntimeError("every diagnostic-count topic must be selected for playback")
    for index, (_, topic, _) in enumerate(rows):
        selected_topic_counts[topic] += 1
        if topic in total_counts:
            total_counts[topic] += 1
        if (init_index is not None and index < init_index and topic in before_counts):
            before_counts[topic] += 1
    minimums = config["pre_init_min_counts"]
    if set(minimums) != set(required_topics) or any(int(count) <= 0 for count in minimums.values()):
        raise RuntimeError("pre_init_min_counts must give a positive count for every required sensor topic")
    shortfall = {topic: {"observed": count, "minimum": int(minimums[topic])}
                 for topic, count in before_counts.items() if count < int(minimums[topic])}
    if shortfall and not native_init:
        raise RuntimeError(f"required sensor history is insufficient in short warmup window: {shortfall}")

    histories: dict[str, list[int]] = {topic: [] for topic in header_topics}
    if topic_pub_init:
        history_end = check_topic_pub_warmup_bound(
            rows, int(init["header_ns"]),
            int(config["native_initialization"]["max_warmup_ns"])) + 1
    else:
        history_end = init_index if init_index is not None else len(rows)
    history_rows = rows[:history_end]
    for _, topic, h_ns in history_rows:
        if topic in histories:
            histories[topic].append(h_ns)
            if init["header_ns"] is not None and h_ns > init["header_ns"]:
                raise RuntimeError(f"pre-initialization sensor Header exceeds init Header: {topic} "
                                   f"{h_ns} > {init['header_ns']}")
    header_history = (_check_header_history(config, init["header_ns"], histories)
                      if init["header_ns"] is not None else
                      {topic: {"history_count": len(stamps), "runtime_checked_at_native_init": True}
                       for topic, stamps in histories.items()})

    return {
        "bag_path": str(bag), "bag_sha256": _bag_sha256(bag), "topic_types": topic_types,
        "rows": rows, "init_index": init_index, "init": init,
        "pre_init_counts": before_counts, "total_counts": total_counts,
        "selected_topic_counts": selected_topic_counts,
        "sensor_header_history": header_history,
        "recorded_clock_count": len(clock_rows), "max_clock_record_delta_ns": max_clock_record_delta,
        "clock_source": "rosbag2_player_record_timeline" if generated_clock else "recorded_bag_topic",
        "first_record_ns": rows[0][0], "last_record_ns": rows[-1][0],
        "record_window_start_ns": window_start_ns, "record_window_end_ns": window_end_ns,
        "selected_duration_ns": rows[-1][0] - rows[0][0],
        "selected_event_count": len(rows),
        "pre_init_warmup_ns": int(config["pre_init_warmup_ns"]),
        "event_window_after_init_ns": int(config["event_window_after_init_ns"]),
    }


def _prepare_barrier_bag(config: dict[str, Any], output: Path,
                         source_audit: dict[str, Any] | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
    """Copy selected records and place the init record after a source /clock tick.

    The CDR payload and Header are byte-identical. Only the derived bag record
    time changes, to the second recorded clock tick whose ROS time is at or after
    the event Header. The first tick is therefore a distinct earlier player
    event which the coordinator can observe before stepping initialization.
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    source = Path(config["bag_path"]).resolve()
    destination = output / "prepared_barrier_input"
    reuse_path = config.get("reuse_prepared_input_path")
    if reuse_path:
        # Resume a completed streaming preparation after an interrupted runner
        # bookkeeping step. Re-qualify both bags and payload fingerprints below;
        # the reused input is never trusted from its filename alone.
        destination = Path(reuse_path).resolve()
        if not destination.is_dir() or not (destination / "metadata.yaml").is_file():
            raise RuntimeError(f"reuse_prepared_input_path is not a complete MCAP bag: {destination}")
        if source_audit is None:
            raise RuntimeError("prepared-input reuse requires the source input audit")
        init = source_audit["init"]
        window_start_ns, window_end_ns = (source_audit["record_window_start_ns"],
                                          source_audit["record_window_end_ns"])
        eligible = sorted((row[0], row[2]) for row in source_audit["rows"]
                          if row[1] == config.get("clock_topic", "/clock") and
                          row[0] >= init["record_ns"] and row[2] is not None and
                          row[2] >= init["header_ns"])
        if len(eligible) < 2:
            raise RuntimeError("source audit lacks two original clock ticks for barrier requalification")
        barrier_record_ns, barrier_clock_ns = eligible[0]
        delivery_record_ns, delivery_clock_ns = eligible[1]
        delay_ns = delivery_record_ns - init["header_ns"]
        clock_age_limit = int(config["initialization"]["max_clock_header_age_ns"])
        if (delivery_clock_ns < init["header_ns"] or
                delivery_clock_ns - init["header_ns"] > clock_age_limit):
            raise RuntimeError("reused initialization delivery clock violates freshness contract")
        if abs(delay_ns) > int(config["initialization"].get("max_delivery_delay_ns", 20_000_000)):
            raise RuntimeError("reused initialization record delay violates production delivery contract")
        source_payloads = _payload_fingerprints(Path(config["bag_path"]).resolve(), config["topics"],
                                                config.get("storage_id", "mcap"),
                                                window_start_ns, window_end_ns)
        derived_payloads = _payload_fingerprints(destination, config["topics"],
                                                 config.get("storage_id", "mcap"))
        if source_payloads != derived_payloads:
            raise RuntimeError("reused prepared input payload fingerprints differ from the selected source window")
        manifest = {
            "status": "PREPARED_REUSED_AND_REQUALIFIED",
            "source_bag": str(Path(config["bag_path"]).resolve()),
            "source_bag_sha256": source_audit["bag_sha256"],
            "derived_bag": str(destination), "derived_bag_sha256": _bag_sha256(destination),
            "initialization_topic": config["initialization"]["topic"],
            "initialization_payload_unchanged": True,
            "initialization_payload_sha256": init["payload_sha256"],
            "initialization_header_ns": init["header_ns"], "source_record_ns": init["record_ns"],
            "derived_record_ns": delivery_record_ns, "delivery_delay_ns": delay_ns,
            "initialization_clock_age_ns": delivery_clock_ns - init["header_ns"],
            "barrier_clock_payload_ns": barrier_clock_ns,
            "initialization_delivery_clock_payload_ns": delivery_clock_ns,
            "transformation": "reused runner-prepared input; selected payload fingerprints rechecked; only initialization record time is moved",
            "selected_topic_payloads_unchanged": True,
            "record_window_start_ns": window_start_ns, "record_window_end_ns": window_end_ns,
            "selected_event_count": sum(item["count"] for item in derived_payloads.values()),
            "selected_payload_fingerprints_source": source_payloads,
            "selected_payload_fingerprints_derived": derived_payloads,
        }
        (output / "prepared_input_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        derived_config = dict(config)
        derived_config["bag_path"] = str(destination)
        derived_config["record_window_start_ns"] = window_start_ns
        derived_config["record_window_end_ns"] = window_end_ns
        derived_config["initialization"] = dict(config["initialization"])
        derived_config["initialization"]["max_record_header_delta_ns"] = abs(delay_ns)
        return derived_config, manifest
    if destination.exists():
        raise RuntimeError(f"refusing to overwrite prepared input: {destination}")
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id=config.get("storage_id", "mcap")),
                rosbag2_py.ConverterOptions("", ""))
    all_metadata = {item.name: item for item in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=config["topics"]))
    clock_class = get_message(all_metadata[config.get("clock_topic", "/clock")].type)
    init_topic = config["initialization"]["topic"]
    init_header_ns = None
    init_record_ns = None
    candidate_clocks: list[tuple[int, int, int]] = []
    index = 0
    while reader.has_next():
        topic, payload, record_ns = reader.read_next()
        record_ns = int(record_ns)
        if topic == init_topic:
            cls = get_message(all_metadata[topic].type)
            msg = deserialize_message(payload, cls)
            h = header_for(topic, msg, config["initialization"].get("header_path", "header"))
            init_header_ns = stamp_ns(h.stamp)
            init_record_ns = record_ns
        elif topic == config.get("clock_topic", "/clock"):
            msg = deserialize_message(payload, clock_class)
            candidate_clocks.append((record_ns, stamp_ns(msg.clock), index))
        index += 1
    if init_header_ns is None or init_record_ns is None:
        raise RuntimeError("cannot prepare barrier bag without one initialization event")
    window_start_ns, window_end_ns = _window_bounds(config, init_record_ns)
    candidate_clocks = [item for item in candidate_clocks
                        if window_start_ns <= item[0] <= window_end_ns]
    eligible = sorted((record, clock, source_index) for record, clock, source_index in candidate_clocks
                      if record >= init_record_ns and clock >= init_header_ns)
    if len(eligible) < 2:
        raise RuntimeError("two recorded /clock events are required to establish a distinct init barrier")
    barrier_record_ns, barrier_clock_ns, barrier_source_index = eligible[0]
    delivery_record_ns, delivery_clock_ns, delivery_source_index = eligible[1]
    clock_age_limit = int(config["initialization"]["max_clock_header_age_ns"])
    if delivery_clock_ns < init_header_ns or delivery_clock_ns - init_header_ns > clock_age_limit:
        raise RuntimeError(f"initialization /clock payload age violates production timing contract: "
                           f"age_ns={delivery_clock_ns - init_header_ns}, limit_ns={clock_age_limit}")
    delay_ns = delivery_record_ns - init_header_ns
    if abs(delay_ns) > int(config["initialization"].get("max_delivery_delay_ns", 20_000_000)):
        raise RuntimeError(f"next eligible recorded /clock is {delay_ns} ns after init Header")

    # Stream the selected window into the derived bag. The previous version
    # retained every serialized message in a Python list before writing; for
    # multi-hundred-second point-cloud runs that duplicated many gigabytes in
    # RAM. Only the single initialization payload is buffered. It is written
    # immediately after the second eligible original /clock event.
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(destination), storage_id=config.get("storage_id", "mcap")),
                rosbag2_py.ConverterOptions("", ""))
    for topic_id, topic in enumerate(config["topics"], start=1):
        metadata = all_metadata[topic]
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=topic_id, name=metadata.name, type=metadata.type,
            serialization_format=metadata.serialization_format,
            offered_qos_profiles=getattr(metadata, "offered_qos_profiles", [])))
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id=config.get("storage_id", "mcap")),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=config["topics"]))
    pending_init: bytes | None = None
    init_payload_sha256 = None
    selected_count = 0
    first_written_ns = None
    last_written_ns = None
    source_index = 0
    while reader.has_next():
        topic, payload, record_ns = reader.read_next()
        record_ns = int(record_ns)
        current_index = source_index
        source_index += 1
        if record_ns < window_start_ns or record_ns > window_end_ns:
            continue
        if topic == init_topic:
            if pending_init is not None:
                raise RuntimeError("multiple initialization payloads encountered during barrier copy")
            pending_init = bytes(payload)
            init_payload_sha256 = hashlib.sha256(pending_init).hexdigest()
            continue
        writer.write(topic, payload, record_ns)
        selected_count += 1
        first_written_ns = record_ns if first_written_ns is None else first_written_ns
        last_written_ns = record_ns
        if (topic == config.get("clock_topic", "/clock") and
                current_index == delivery_source_index):
            if pending_init is None:
                raise RuntimeError("delivery clock appeared before the initialization payload")
            writer.write(init_topic, pending_init, delivery_record_ns)
            selected_count += 1
            last_written_ns = delivery_record_ns
    if pending_init is None or init_payload_sha256 is None:
        raise RuntimeError("initialization payload was not found during barrier copy")
    if last_written_ns is None or first_written_ns is None:
        raise RuntimeError("barrier copy produced an empty selected window")
    del writer

    source_payloads = _payload_fingerprints(source, config["topics"], config.get("storage_id", "mcap"),
                                            window_start_ns, window_end_ns)
    derived_payloads = _payload_fingerprints(destination, config["topics"], config.get("storage_id", "mcap"))
    payloads_unchanged = source_payloads == derived_payloads
    if not payloads_unchanged:
        raise RuntimeError("derived bag changed a selected topic payload or per-topic message order")

    manifest = {
        "status": "PREPARED", "source_bag": str(source), "source_bag_sha256": _bag_sha256(source),
        "derived_bag": str(destination), "derived_bag_sha256": _bag_sha256(destination),
        "initialization_topic": init_topic, "initialization_payload_unchanged": True,
        "initialization_payload_sha256": init_payload_sha256,
        "initialization_header_ns": init_header_ns, "source_record_ns": init_record_ns,
        "derived_record_ns": delivery_record_ns, "delivery_delay_ns": delay_ns,
        "initialization_clock_age_ns": delivery_clock_ns - init_header_ns,
        "barrier_clock_payload_ns": barrier_clock_ns,
        "initialization_delivery_clock_payload_ns": delivery_clock_ns,
        "transformation": "only initialization MCAP record time moved to the second original /clock record whose payload time is >= its unchanged Header; all other payloads and record times are retained",
        "event_order": "the first eligible original /clock record is a separate earlier player event; the initialization event follows a later original clock record",
        "selected_topic_payloads_unchanged": payloads_unchanged,
        "record_window_start_ns": window_start_ns, "record_window_end_ns": window_end_ns,
        "selected_first_record_ns": first_written_ns, "selected_last_record_ns": last_written_ns,
        "selected_duration_ns": last_written_ns - first_written_ns,
        "selected_event_count": selected_count,
        "selected_payload_fingerprints_source": source_payloads,
        "selected_payload_fingerprints_derived": derived_payloads,
    }
    (output / "prepared_input_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    derived_config = dict(config)
    derived_config["bag_path"] = str(destination)
    derived_config["record_window_start_ns"] = window_start_ns
    derived_config["record_window_end_ns"] = window_end_ns
    derived_config["initialization"] = dict(config["initialization"])
    derived_config["initialization"]["max_record_header_delta_ns"] = abs(delay_ns)
    return derived_config, manifest


_ESKF_FILES = {"eskf_node", "libeskf_ros.so", "libeskf_core.so"}


def _file_snapshot(paths) -> dict:
    # A barrier preparation can take minutes. Reuse hashes across repetitions
    # only while their exact files, including symlink targets, remain unchanged.
    snapshot = {}
    for path in paths:
        stat = Path(path).stat()
        snapshot[str(path)] = (stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)
    return snapshot


def _source_identity() -> dict[str, str]:
    def git(*args: str) -> str:
        return subprocess.check_output(["git", "--no-optional-locks", *args],
                                       cwd=Path(__file__).resolve().parent, text=True).strip()
    return {"branch": git("branch", "--show-current"), "commit": git("rev-parse", "HEAD"),
            "status": git("status", "--porcelain"), "runner_sha256": sha256(Path(__file__))}


def _runtime_contract(config: dict[str, Any], source_audit: dict[str, Any] | None = None) -> dict:
    """Bind the *configured input* (not a subsequently prepared bag) to a reviewed manifest."""
    contract = config.get("runtime_contract")
    if not isinstance(contract, dict) or not contract:
        raise RuntimeError("missing runtime_contract; archived configs are not execution certificates")
    if source_audit is not None:
        if source_audit["bag_sha256"] != contract.get("bag_sha256"):
            raise RuntimeError("configured bag SHA256 differs from runtime_contract.bag_sha256")
        return contract

    expected_kind = "prepared" if config.get("prepared_input_certificate") else "raw"
    if contract.get("input_kind") != expected_kind:
        raise RuntimeError("runtime_contract.input_kind must be raw or prepared with prepared_input_certificate")
    dataset = contract.get("dataset")
    domain = contract.get("domain")
    if not isinstance(dataset, str) or not dataset.strip() or domain not in ("simulation", "real_vehicle"):
        raise RuntimeError("runtime_contract requires a dataset and domain: simulation or real_vehicle")
    if dataset.upper().startswith("SIM-") and domain != "simulation":
        raise RuntimeError("SIM dataset cannot use a real_vehicle contract")
    clock_source = contract.get("clock_source", "recorded")
    init_mode = config["initialization"].get("mode", "bag")
    target = config["expected_node"]
    if clock_source not in {"recorded", "rosbag_player"}:
        raise RuntimeError("runtime_contract.clock_source must be recorded or rosbag_player")
    if clock_source == "rosbag_player" and (domain != "real_vehicle" or init_mode not in {"native", "topic_pub"}):
        raise RuntimeError("rosbag_player clock requires a real_vehicle native-initialization contract")
    if init_mode not in {"bag", "native", "topic_pub"} or (init_mode in {"native", "topic_pub"} and
            (domain != "real_vehicle" or not config.get("native_initialization", {}).get("max_warmup_ns"))):
        raise RuntimeError("native initialization requires a bounded real-vehicle warmup contract")
    if init_mode in {"native", "topic_pub"}:
        init = config["initialization"]
        check = config.get("internal_topic_checks", {}).get(init.get("topic"), {})
        expected_publisher = (("/" + str(config.get("native_initialization", {}).get("publisher_node", "")).strip("/"))
                              if init_mode == "topic_pub" else "/global_init_node")
        if (init.get("type") != "geometry_msgs/msg/PoseWithCovarianceStamped" or
                check.get("publisher") != expected_publisher or
                check.get("subscriber") != target or check.get("type") != init.get("type")):
            raise RuntimeError("native initialization must pin global_init -> ESKF or its configured topic publisher endpoint")
        if init_mode == "topic_pub":
            gate = config["native_initialization"]
            pose = gate.get("pose_message")
            if (("/" + str(gate.get("publisher_node", "")).strip("/")) != check.get("publisher") or
                    gate.get("source_topic") != "/localization/pose_with_covariance" or
                    type(gate.get("pose_header_ns")) is not int or
                    not isinstance(pose, dict) or
                    stamp_ns_from_mapping(pose.get("header", {}).get("stamp", {})) != gate["pose_header_ns"] or
                    pose.get("header", {}).get("frame_id") != config["initialization"].get("frame_id", "map")):
                raise RuntimeError("topic_pub initialization must pin the source EKF pose Header and payload")
    if clock_source == "rosbag_player":
        hz = config.get("clock_publish_hz")
        if type(hz) not in (int, float) or not 1 <= hz <= 1000:
            raise RuntimeError("rosbag_player clock requires clock_publish_hz in [1, 1000]")
    if not re.fullmatch("[0-9a-f]{64}", str(contract.get("bag_sha256", ""))):
        raise RuntimeError("runtime_contract.bag_sha256 must pin the configured input")
    for group in ("artifacts", "loaded_files", "parameters"):
        if not isinstance(contract.get(group), dict) or not contract[group]:
            raise RuntimeError(f"runtime_contract.{group} must be a nonempty mapping")
    if not contract["parameters"].get(target):
        raise RuntimeError(f"runtime_contract.parameters must pin effective parameters for {target}")
    for node, values in contract["parameters"].items():
        if not node.startswith("/") or not isinstance(values, dict) or any(
                v is None or isinstance(v, dict) for v in values.values()):
            raise RuntimeError(f"expected absolute node and dotted parameter keys: {node}")
        if values.get("use_sim_time", True) is not True:
            raise RuntimeError(f"{node} must use the bag clock")
    traces = config.get("trace_parameter_overrides", {})
    if (not traces.get("research.state_trace_path") or
            traces["research.state_trace_path"] != config["result_file"].removeprefix("${run_dir}/") or
            traces.keys() & config.get("parameter_overrides", {}).keys() or
            len(set(traces.values())) != len(traces) or any(
                not p or Path(p).is_absolute() or ".." in Path(p).parts for p in traces.values())):
        raise RuntimeError("result_file must bind to a unique run-local research.state_trace_path")
    if not any("${param_file}" in item for item in config["stack_command"]):
        raise RuntimeError("stack_command does not use the generated ${param_file}")
    artifacts = {Path(p).resolve() for p in contract["artifacts"]}
    for key in ("qos_override_file", "parameter_file"):
        if not config.get(key) or Path(config[key]).resolve() not in artifacts:
            raise RuntimeError(f"runtime_contract.artifacts must include {key}")
    command = config["stack_command"]
    # Only inspect arguments. Never execute a shell prefix to "probe" the environment.
    argv = shlex.split(command[-1]) if len(command) >= 3 and command[-2] in ("-c", "-lc") else command
    launch = [Path(s) for s in argv if s.endswith(".launch.py")]
    if len(launch) != 1 or not launch[0].is_absolute() or launch[0].resolve() not in artifacts:
        raise RuntimeError("pin the absolute entry launch file actually named in stack_command")
    loaded = {Path(p).name for p in contract["loaded_files"]}
    if not _ESKF_FILES <= loaded or len(loaded) != len(contract["loaded_files"]):
        raise RuntimeError(f"loaded_files must pin unique basenames including {sorted(_ESKF_FILES)}")
    consumers = contract.get("loaded_file_consumers", {})
    if (not isinstance(consumers, dict) or any(
            name not in loaded or not isinstance(paths, list) or len(paths) < 2 or
            any(not isinstance(path, str) or not Path(path).is_absolute() for path in paths) or
            len({str(Path(path).resolve()) for path in paths}) != len(paths)
            for name, paths in consumers.items())):
        raise RuntimeError("loaded_file_consumers must pin distinct absolute process paths for shared libraries")
    markers = contract.get("startup_log_contains", [])
    if not isinstance(markers, list) or any(not isinstance(s, str) or not s.strip() for s in markers):
        raise RuntimeError("startup_log_contains must be a list of nonempty literal strings")
    inputs = contract.get("input_subscribers", {})
    if not isinstance(inputs, dict) or any(
            t not in config["topics"] or not n.startswith("/") for t, n in inputs.items()):
        raise RuntimeError("input_subscribers must map selected bag topics to absolute node names")
    lidar = {t for t in config["topics"] if t.endswith("/points") and "lidar" in t}
    if lidar:
        if (not lidar <= inputs.keys() or not config.get("activation_service") or
                not config.get("internal_topic_checks") or
                int(config.get("internal_source_min_counts", {}).get("LIDAR", 0)) < 1):
            raise RuntimeError("raw LiDAR requires input_subscribers, activation and internal LiDAR checks")
        if not markers or not any(p.suffix.lower() == ".pcd" for p in artifacts):
            raise RuntimeError("raw LiDAR requires pinned map and startup_log_contains evidence")
        if dataset.upper() == "SIM-1":
            if not {"lidar_fusion_undistorition_node", "liblidar_ndt.so"} <= loaded or any(
                    "_v1" in p for p in contract["loaded_files"]):
                raise RuntimeError("SIM-1 requires native simulation fusion/NDT, not real-car v1")

    for group in ("artifacts", "loaded_files"):
        for name, digest in contract[group].items():
            path = Path(name)
            if not path.is_absolute() or not path.is_file() or sha256(path) != digest:
                raise RuntimeError(f"runtime_contract.{group}: missing file or SHA256 mismatch: {path}")
    if lidar and dataset.upper() == "SIM-1":
        _check_sim1_artifacts(contract)
    limits = contract.get("trace_coverage", {})
    if (not isinstance(limits, dict) or set(limits) - {"min_rows", "max_gap_ns", "start_ns", "end_ns"} or
            any(type(v) is not int or v < 0 for v in limits.values()) or
            limits.get("start_ns", 0) > limits.get("end_ns", 2**63 - 1)):
        raise RuntimeError("invalid runtime_contract.trace_coverage")
    return contract


def _verify_build(loaded_files: dict[str, str]) -> str:
    """Reuse the workspace's commit, dependency, ROS prefix and ldd checks."""
    workspace = "/media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace"
    check = subprocess.run(["bash", workspace, "verify"], capture_output=True, text=True, timeout=120)
    if check.returncode or "ESKF_OVERLAY_OK" not in check.stdout.splitlines():
        raise RuntimeError(f"eskf-workspace verify failed: {check.stderr[-1000:]}")
    install = next(line.split("=", 1)[1] for line in check.stdout.splitlines() if line.startswith("install="))
    prefix = Path(install) / "eskf_localizer"
    for name in loaded_files:
        path = Path(name)
        if path.name in _ESKF_FILES:
            expected = prefix / "lib" / ("eskf_localizer" if path.name == "eskf_node" else "") / path.name
            if path.resolve() != expected.resolve():
                raise RuntimeError(f"stale ESKF build: expected {expected}, got {path}")
    return str(prefix)


def _stack_processes(pid: int):
    """Follow only our launch descendants, including children in separate process groups."""
    pending, seen = [pid], set()
    while pending:
        child = pending.pop()
        if child in seen:
            continue
        seen.add(child)
        proc = Path("/proc") / str(child)
        for children in proc.glob("task/*/children"):
            try:
                pending.extend(map(int, children.read_text().split()))
            except FileNotFoundError:
                continue  # short-lived launch thread
        yield proc


def _validate_loaded_consumers(observed: dict[str, set[int]], executables: dict[int, str],
                               allowed_consumers: dict[str, list[str]]) -> dict[str, int | list[int]]:
    result: dict[str, int | list[int]] = {}
    for name, pids in observed.items():
        if len(pids) > 1:
            actual = {str(Path(executables[pid]).resolve()) for pid in pids}
            expected = {str(Path(path).resolve()) for path in allowed_consumers.get(name, [])}
            if not expected or actual != expected:
                raise RuntimeError(f"unexpected multiple stack processes mapped {name}: "
                                   f"expected {sorted(expected)}, got {sorted(actual)}")
        result[name] = next(iter(pids)) if len(pids) == 1 else sorted(pids)
    return result


def _check_loaded_files(expected: dict[str, str], stack_pid: int,
                        allowed_consumers: dict[str, list[str]] | None = None) -> dict[str, int | list[int]]:
    """Match real mapped objects and inodes; a copy in another process is not proof."""
    files = {Path(name).name: Path(name).resolve(strict=True) for name in expected}
    observed: dict[str, set[int]] = {}
    executables: dict[int, str] = {}
    for proc in _stack_processes(stack_pid):
        try:
            exe = (proc / "exe").resolve(strict=True)
            maps = (proc / "maps").read_text().splitlines()
        except (FileNotFoundError, ProcessLookupError):
            continue
        for line in maps:
            row = line.split(maxsplit=5)
            if len(row) != 6 or not row[5].startswith("/"):
                continue
            name = Path(row[5].removesuffix(" (deleted)")).name
            if name not in files:
                continue
            path = files[name]
            stat = path.stat()
            dev = tuple(int(v, 16) for v in row[3].split(":"))
            if (Path(row[5]).resolve() != path or stat.st_ino != int(row[4]) or
                    dev != (os.major(stat.st_dev), os.minor(stat.st_dev)) or
                    (".so" not in name and exe != path)):
                raise RuntimeError(f"unexpected runtime file for {name}: {row[5]} (expected {path})")
            pid = int(proc.name)
            observed.setdefault(name, set()).add(pid)
            executables[pid] = str(exe)
    if missing := files.keys() - observed.keys():
        raise RuntimeError(f"required runtime files not loaded by launched stack: {sorted(missing)}")
    if len({next(iter(observed[n])) for n in _ESKF_FILES if n in observed}) > 1:
        raise RuntimeError("ESKF executable and libraries are not in the same process")
    for name, digest in expected.items():
        if sha256(Path(name)) != digest:
            raise RuntimeError(f"loaded file SHA256 changed: {name}")
    return _validate_loaded_consumers(observed, executables, allowed_consumers or {})


def _check_topic_types(topic: str, expected: str, endpoints: list[Any]) -> None:
    observed = [ep.topic_type for ep in endpoints]
    if not expected or not observed or any(value != expected for value in observed):
        raise RuntimeError(f"topic type mismatch on {topic}: expected {expected}, got {observed}")


def _check_sim1_artifacts(contract: dict) -> None:
    # These native components use compiled-in YAML paths, not ROS parameters.
    binaries = {Path(p).name: Path(p) for p in contract["loaded_files"]}
    settings = {}
    for library, filename in (("liblidar_fusion_undistorition.so", "lidar_fusion_undistorition_param.yaml"),
                              ("liblidar_ndt.so", "lidar_ndt_param.yaml")):
        paths = [p for p in contract["artifacts"] if Path(p).name == filename]
        if (len(paths) != 1 or library not in binaries or
                os.fsencode(paths[0]) + b"\0" not in binaries[library].read_bytes()):
            raise RuntimeError(f"SIM-1 requires the compiled {filename} path for {library}")
        settings[library] = yaml.safe_load(Path(paths[0]).read_text())
    fusion, ndt = settings.values()
    reference = Path(__file__).resolve().parents[1] / "sim1/lidar_fusion_sim.yaml"
    sim = yaml.safe_load(reference.read_text())
    if (fusion.get("use_undistortion") is not False or fusion.get("undistort_to_frame_end") is not False
            or fusion.get("lidar_external") != sim["lidar_external"]):
        raise RuntimeError("SIM-1 fusion deskew, timestamp or extrinsics mismatch")
    if not Path(ndt["pcd_path"]).is_absolute() or Path(ndt["pcd_path"]).resolve() not in {
            Path(p).resolve() for p in contract["artifacts"] if p.lower().endswith(".pcd")}:
        raise RuntimeError("SIM-1 NDT configured PCD is not pinned by runtime_contract")


def _check_trace_coverage(trace: Path, stamps: list[str], contract: dict) -> dict:
    with trace.open(newline="") as stream:
        fields = next(csv.reader(stream))
    if not {"state_header_ns", "event_cutoff_id"} <= set(fields):
        raise RuntimeError(f"native trace needs state_header_ns and event_cutoff_id: {trace}")
    times = list(map(int, stamps))
    coverage = {"rows": len(times), "first_header_ns": times[0], "last_header_ns": times[-1],
                "max_gap_ns": max((b - a for a, b in zip(times, times[1:])), default=0)}
    limits = contract.get("trace_coverage", {})
    for key, metric in (("min_rows", "rows"), ("max_gap_ns", "max_gap_ns"),
                        ("start_ns", "first_header_ns"), ("end_ns", "last_header_ns")):
        if key in limits:
            over = coverage[metric] > limits[key] if key in ("start_ns", "max_gap_ns") else coverage[metric] < limits[key]
            if over:
                raise RuntimeError(f"state trace coverage failed {key}={limits[key]}: {coverage}")
    return coverage


class ReplayCoordinator:
    def __init__(self, config: dict[str, Any], run_dir: Path, domain_id: int,
                 bag_audit: dict[str, Any], stack_log: Path):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter_client import AsyncParameterClient
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import Odometry
        from rosbag2_interfaces.srv import Burst, PlayNext, TogglePaused, IsPaused
        from std_srvs.srv import Trigger, SetBool
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

        self.rclpy = rclpy
        self.config = config
        self.run_dir = run_dir
        self.domain_id = domain_id
        self.audit = bag_audit
        self.event_log = stack_log
        self.init_header = bag_audit["init"].get("header_ns")
        self.native_init_log: str | None = None
        self.native_init_details: dict[str, Any] | None = None
        self.external_init_publisher: dict[str, Any] | None = None
        self.external_init_delivery_index: int | None = None
        self.external_pre_init_counts: dict[str, int] | None = None
        rclpy.init(args=None)
        self.node = Node("replay_test_runner")
        self.clock_ns: int | None = None
        self.clock_first_ns: int | None = None
        self.clock_count = 0
        self.clock_backwards = 0
        self.states: list[str] = []
        self.diag: dict[str, dict[str, str]] = {}
        self.output_samples: list[tuple[int, int | None, int]] = []
        clock_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                               reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(Clock, config.get("clock_topic", "/clock"), self._clock_cb, clock_qos)
        self.node.create_subscription(String, config.get("state_topic", "/eskf_state"), self._state_cb, 100)
        self.node.create_subscription(DiagnosticArray, config.get("diagnostics_topic", "/diagnostics"),
                                      self._diag_cb, 100)
        if config.get("output_topic"):
            self.node.create_subscription(Odometry, config["output_topic"], self._output_cb, 100)
        self.play_next = self.node.create_client(PlayNext, "/rosbag2_player/play_next")
        self.burst = self.node.create_client(Burst, "/rosbag2_player/burst")
        self.toggle = self.node.create_client(TogglePaused, "/rosbag2_player/toggle_paused")
        self.is_paused = self.node.create_client(IsPaused, "/rosbag2_player/is_paused")
        self._Burst, self._PlayNext, self._TogglePaused, self._IsPaused, self._Trigger = Burst, PlayNext, TogglePaused, IsPaused, Trigger
        self._SetBool = SetBool
        self.activation_cfg = config.get("activation_service")
        self.activation_client = (self.node.create_client(SetBool, self.activation_cfg["name"])
                                  if self.activation_cfg else None)
        self.map_switch_cfg = config.get("map_switch")
        self.map_switch_client = (self.node.create_client(Trigger, self.map_switch_cfg["service"])
                                  if self.map_switch_cfg else None)
        self.map_switch_result: dict[str, Any] | None = None
        self.parameters = AsyncParameterClient(self.node, config["expected_node"])

    def _clock_cb(self, msg: Any) -> None:
        value = stamp_ns(msg.clock)
        if self.clock_first_ns is None:
            self.clock_first_ns = value
        if self.clock_ns is not None and value < self.clock_ns:
            self.clock_backwards += 1
        self.clock_ns = value
        self.clock_count += 1

    def _state_cb(self, msg: Any) -> None:
        self.states.append(msg.data)

    def _diag_cb(self, msg: Any) -> None:
        for status in msg.status:
            self.diag[status.name] = {item.key: item.value for item in status.values}
            self.diag[status.name]["message"] = status.message

    def _output_cb(self, msg: Any) -> None:
        header_ns = stamp_ns(msg.header.stamp)
        steady_ns = time.monotonic_ns()
        self.output_samples.append((header_ns, self.clock_ns, steady_ns))

    def spin_until(self, predicate, timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError(f"timed out waiting for {what}")

    def _call(self, client: Any, request: Any, timeout: float, name: str) -> Any:
        self.spin_until(client.service_is_ready, timeout, f"service {name}")
        future = client.call_async(request)
        self.spin_until(future.done, timeout, f"service response {name}")
        response = future.result()
        if response is None:
            raise RuntimeError(f"service {name} returned no response")
        return response

    def _names(self) -> set[str]:
        return {f"{namespace.rstrip('/')}/{name}" if namespace != "/" else f"/{name}"
                for name, namespace in self.node.get_node_names_and_namespaces()}

    def _endpoints(self, topic: str, publisher: bool = False) -> list[Any]:
        fn = self.node.get_publishers_info_by_topic if publisher else self.node.get_subscriptions_info_by_topic
        return list(fn(topic))

    def _target_endpoints(self, topic: str) -> list[Any]:
        target = self.config["expected_node"].rstrip("/")
        return [ep for ep in self._endpoints(topic)
                if f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == target]

    def _subscriptions_visible(self) -> bool:
        return all(self._target_endpoints(topic) for topic in self.config["subscription_topics"])

    def _check_internal_topics(self) -> dict[str, Any]:
        report = {}
        for topic, contract in self.config.get("internal_topic_checks", {}).items():
            expected_pub = str(contract["publisher"]).rstrip("/")
            expected_sub = str(contract["subscriber"]).rstrip("/")
            pubs = [ep for ep in self._endpoints(topic, publisher=True)
                    if f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == expected_pub]
            subs = [ep for ep in self._endpoints(topic)
                    if f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == expected_sub]
            external_init = (self.config["initialization"].get("mode") == "topic_pub" and
                             topic == self.config["initialization"]["topic"])
            if external_init and not pubs:
                if len(subs) != 1 or len(self._endpoints(topic)) != 1:
                    raise RuntimeError(f"external initialization subscriber does not match {topic}")
                sub_type = getattr(subs[0], "topic_type", None)
                if sub_type != contract.get("type"):
                    raise RuntimeError(f"external initialization subscriber type mismatch on {topic}")
                report[topic] = {"publisher": "awaiting_ros2_topic_pub",
                                 "subscriber": expected_sub, "type": sub_type}
                continue
            if len(pubs) != 1 or len(subs) != 1 or len(self._endpoints(topic, publisher=True)) != 1:
                raise RuntimeError(f"internal topic endpoints do not match {topic}: "
                                   f"publisher={len(pubs)} subscriber={len(subs)}")
            expected_type = contract.get("type")
            pub_type = getattr(pubs[0], "topic_type", None)
            sub_type = getattr(subs[0], "topic_type", None)
            if not expected_type or pub_type != expected_type or sub_type != expected_type:
                raise RuntimeError(f"internal topic type mismatch on {topic}: "
                                   f"expected={expected_type}, publisher={pub_type}, subscriber={sub_type}")
            offered_profile, requested_profile = pubs[0].qos_profile, subs[0].qos_profile
            offered = {"reliability": qos_label(offered_profile.reliability, "reliability"),
                       "durability": qos_label(offered_profile.durability, "durability")}
            requested = {"reliability": qos_label(requested_profile.reliability, "reliability"),
                         "durability": qos_label(requested_profile.durability, "durability")}
            _check_qos_compatible(offered, requested, topic)
            report[topic] = {"publisher": expected_pub, "subscriber": expected_sub,
                             "type": pub_type, "offered_qos": offered, "requested_qos": requested}
        return report

    def _check_subscriptions(self) -> dict[str, Any]:
        qos_report = {}
        overrides = yaml.safe_load(Path(self.config["qos_override_file"]).read_text())
        for topic in self.config["subscription_topics"]:
            eps = self._target_endpoints(topic)
            if not eps:
                raise RuntimeError(f"expected node has no subscription on {topic}")
            if topic in self.audit["topic_types"]:
                expected_type = self.audit["topic_types"][topic]
            elif topic in self.config.get("internal_topic_checks", {}):
                expected_type = self.config["internal_topic_checks"][topic].get("type")
            elif topic == self.config["initialization"]["topic"] and \
                    self.config["initialization"].get("mode") in {"native", "topic_pub"}:
                expected_type = self.config["initialization"].get("type")
            else:
                raise RuntimeError(f"no pinned message type for ESKF subscription {topic}")
            _check_topic_types(topic, expected_type, eps)
            profiles = [ep.qos_profile for ep in eps]
            qos_report[topic] = [{"reliability": qos_label(p.reliability, "reliability"),
                                  "durability": qos_label(p.durability, "durability"),
                                  "history": qos_label(p.history, "history"), "depth": int(p.depth)}
                                 for p in profiles]
            if topic == self.config["initialization"]["topic"]:
                if any(p["reliability"] != "RELIABLE" or p["durability"] != "TRANSIENT_LOCAL"
                       for p in qos_report[topic]):
                    raise RuntimeError(f"initial pose subscription QoS mismatch: {qos_report[topic]}")
            if topic in self.audit["topic_types"] and topic in _qos_checked_topics(self.config):
                offered = overrides.get(topic)
                if not offered:
                    raise RuntimeError(f"required sensor publisher has no explicit QoS override: {topic}")
                offered_labels = {key: str(offered[key]).upper() for key in ("reliability", "durability")}
                for requested in qos_report[topic]:
                    _check_qos_compatible(offered_labels, requested, topic)
        return qos_report

    def _check_sim_time(self) -> None:
        future = self.parameters.get_parameters(["use_sim_time"])
        self.spin_until(future.done, 5.0, "use_sim_time parameter")
        values = future.result().values
        if len(values) != 1 or not values[0].bool_value:
            raise RuntimeError("ESKF target does not have use_sim_time=true")
        clock_subs = self._target_endpoints(self.config.get("clock_topic", "/clock"))
        if not clock_subs:
            raise RuntimeError("target has no /clock subscription")

    def _read_parameters(self, node: str, names: list[str]) -> dict:
        from rclpy.parameter import parameter_value_to_python
        from rclpy.parameter_client import AsyncParameterClient

        client = self.parameters if node == self.config["expected_node"] else AsyncParameterClient(self.node, node)
        if not client.wait_for_services(timeout_sec=5.0):
            raise RuntimeError(f"parameter services unavailable for {node}")
        # A composable node may advertise its parameter service just before
        # parameter declaration finishes. Keep the full value check, but let
        # that bounded startup race settle before failing the hard gate.
        deadline = time.monotonic() + 10.0
        while True:
            future = client.get_parameters(names)
            self.spin_until(future.done, 5.0, f"effective parameters for {node}")
            values = future.result().values
            if len(values) == len(names):
                return {k: parameter_value_to_python(v) for k, v in zip(names, values)}
            if time.monotonic() >= deadline:
                raise RuntimeError(f"incomplete parameter response from {node}: "
                                   f"expected {len(names)}, got {len(values)}")
            time.sleep(0.1)

    def _check_runtime_parameters(self, param: Path) -> dict:
        # YAML is the requested state, never evidence of the active state.
        target = self.config["expected_node"]
        by_node = {node: dict(values) for node, values in self.config["runtime_contract"]["parameters"].items()}
        endpoints = _runtime_endpoint_nodes(self.config)
        for node in sorted(_required_stack_nodes(self.config) | endpoints):
            if node in endpoints or not node.endswith("_container"):
                by_node.setdefault(node, {})
        for name, value in _flatten_parameters(yaml.safe_load(param.read_text())["/**"]["ros__parameters"]):
            if name in by_node[target] and (type(value) is not type(by_node[target][name])
                                             or value != by_node[target][name]):
                raise RuntimeError(f"generated parameter conflicts with runtime_contract: {target}.{name}")
            by_node[target][name] = value
        actual = {}
        for node, requested in by_node.items():
            requested["use_sim_time"] = True
            observed = self._read_parameters(node, sorted(requested))
            for key, value in requested.items():
                if value is None or type(observed.get(key)) is not type(value) or observed[key] != value:
                    raise RuntimeError(f"effective parameter mismatch {node}.{key}: "
                                       f"expected {value!r}, got {observed.get(key)!r}")
            actual[node] = observed
        return actual

    def _check_activation_service(self, timeout: float) -> None:
        if self.activation_cfg:
            if (self.activation_cfg.get("data", True) is not True or
                    not self.activation_client.wait_for_service(timeout_sec=timeout)):
                raise RuntimeError(f"SetBool activation service unavailable: {self.activation_cfg['name']}")
            target = self.config["expected_node"]
            namespace, _, name = target.rpartition("/")
            services = dict(self.node.get_service_names_and_types_by_node(name, namespace or "/"))
            if services.get(self.activation_cfg["name"]) != ["std_srvs/srv/SetBool"]:
                raise RuntimeError(f"activation service not owned by {target}")

    def _check_stack(self, param: Path, timeout: float) -> dict:
        contract = self.config["runtime_contract"]
        nodes = set(contract["parameters"]) | _required_stack_nodes(self.config)
        nodes.update(_runtime_endpoint_nodes(self.config))
        self.spin_until(lambda: nodes <= self._names(), timeout, "runtime contract nodes")
        graph = [f"{ns.rstrip('/')}/{n}" for n, ns in self.node.get_node_names_and_namespaces()]
        if duplicated := sorted(n for n in nodes if graph.count(n) != 1):
            raise RuntimeError(f"ambiguous runtime nodes: {duplicated}")
        self._check_activation_service(timeout)
        parameters = self._check_runtime_parameters(param)
        markers = contract.get("startup_log_contains", [])
        for literal in markers:
            self.spin_until(lambda: literal in self.event_log.read_text(errors="replace"),
                            timeout, f"required startup log literal: {literal}")
        if "TF/YAML conflict for" in self.event_log.read_text(errors="replace"):
            raise RuntimeError("startup TF/YAML conflict for sensor extrinsics")
        return {"parameters": parameters, "startup_log_contains": markers,
                "generated_parameter_sha256": sha256(param)}

    def _check_additional_inputs(self, timeout: float) -> dict:
        report = {}
        for topic, name in self.config["runtime_contract"].get("input_subscribers", {}).items():
            def subscribers():
                return [ep for ep in self._endpoints(topic)
                        if f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == name]
            self.spin_until(lambda: subscribers() and self._endpoints(topic, True), timeout,
                            f"live bag connection {topic} -> {name}")
            pubs, subs = self._endpoints(topic, True), subscribers()
            if len(pubs) != 1 or pubs[0].node_name != "rosbag2_player" or pubs[0].node_namespace != "/":
                raise RuntimeError(f"non-unique bag publisher for {topic}")
            _check_topic_types(topic, self.audit["topic_types"][topic], pubs + subs)
            def qos(ep):
                return {key: qos_label(getattr(ep.qos_profile, key), key)
                        for key in ("reliability", "durability")}
            for sub in subs:
                _check_qos_compatible(qos(pubs[0]), qos(sub), topic)
            report[topic] = {"subscriber": name, "type": pubs[0].topic_type,
                             "offered": qos(pubs[0]), "requested": [qos(s) for s in subs]}
        return report

    def _counts(self) -> dict[str, int]:
        values = {}
        for topic, source in self.config.get("diagnostic_source_map", {}).items():
            row = self.diag.get(f"eskf_localizer/receive/{source}", {})
            if "received" in row:
                values[topic] = int(row["received"])
        return values

    def _wait_counts(self, expected: dict[str, int], timeout: float,
                     tolerance: dict[str, int] | None = None) -> None:
        mapping = self.config.get("diagnostic_source_map", {})
        def matched() -> bool:
            return not sensor_count_mismatches(expected, self._counts(), mapping, tolerance)
        try:
            self.spin_until(matched, timeout, f"sensor delivery counts {expected}")
        except RuntimeError as exc:
            mismatch = sensor_count_mismatches(expected, self._counts(), mapping, tolerance)
            raise RuntimeError(f"{exc}; native receive-count mismatch={mismatch}") from exc
        mismatch = sensor_count_mismatches(expected, self._counts(), mapping, tolerance)
        if mismatch:
            raise RuntimeError(f"native input callback counts do not match bag events: {mismatch}")

    def _wait_init(self, timeout: float) -> str:
        def initialized() -> bool:
            return self.diag.get("eskf_localizer/state", {}).get("initialized") == "true"
        self.spin_until(initialized, timeout, "native initialization diagnostic")
        if self.init_header is None:
            pattern = re.compile(r"ESKF_INITIALIZED pose_header_ns=(\d+) state_stamp_ns=(\d+) "
                                 r"pose_age_ms=([0-9.eE+-]+) repropagated=(\d+) aligned=(\d+) "
                                 r"seed=([^ ]+) seed_vx=([0-9.eE+-]+)")
            def native_line():
                if not self.event_log.exists(): return None
                for line in self.event_log.read_text(errors="replace").splitlines():
                    match = pattern.search(line)
                    if match:
                        self.native_init_details = {
                            "pose_header_ns": int(match.group(1)), "state_stamp_ns": int(match.group(2)),
                            "pose_age_ms": float(match.group(3)), "repropagated": bool(int(match.group(4))),
                            "aligned": bool(int(match.group(5))), "seed": match.group(6),
                            "seed_vx": float(match.group(7))}
                        self.init_header = self.native_init_details["pose_header_ns"]
                        return line.strip()
                return None
            self.spin_until(lambda: native_line() is not None, timeout, "native ESKF_INITIALIZED event")
            self.native_init_log = native_line()
            return self.native_init_log
        pattern = re.compile(rf"ESKF_INITIALIZED pose_header_ns={self.init_header}(?:\s|$)")
        self.spin_until(lambda: self.event_log.exists() and pattern.search(self.event_log.read_text(errors="replace")),
                        timeout, "native ESKF_INITIALIZED event")
        return next(line.strip() for line in self.event_log.read_text(errors="replace").splitlines()
                    if f"ESKF_INITIALIZED pose_header_ns={self.init_header}" in line)

    def _publish_external_initial_pose(self) -> dict[str, Any]:
        gate = self.config["native_initialization"]
        pose = gate["pose_message"]
        command = ["ros2", "topic", "pub", "--once", "--use-sim-time",
                   "--qos-reliability", "reliable", "--qos-durability", "transient_local",
                   "--qos-depth", "1", "--wait-matching-subscriptions", "1",
                   "--max-wait-time-secs", "10", "--keep-alive", "1",
                   "--node-name", gate["publisher_node"],
                   self.config["initialization"]["topic"], self.config["initialization"]["type"],
                   json.dumps(pose, separators=(",", ":"))]
        log = self.run_dir / "initialization_topic_pub.log"
        with log.open("w") as stream:
            publisher = subprocess.Popen(command, env=os.environ.copy(), stdout=stream,
                                         stderr=subprocess.STDOUT, text=True)
        expected_pub = "/" + str(gate["publisher_node"]).strip("/")
        try:
            self.spin_until(lambda: any(
                f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == expected_pub and
                ep.topic_type == self.config["initialization"]["type"]
                for ep in self._endpoints(self.config["initialization"]["topic"], publisher=True)),
                float(gate.get("publisher_endpoint_timeout_s", 10)), "configured ros2 topic pub endpoint")
            publisher_ep = next(ep for ep in self._endpoints(self.config["initialization"]["topic"], publisher=True)
                                if f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == expected_pub)
            subscriber_ep = next(ep for ep in self._target_endpoints(self.config["initialization"]["topic"])
                                 if ep.topic_type == self.config["initialization"]["type"])
            offered = {"reliability": qos_label(publisher_ep.qos_profile.reliability, "reliability"),
                       "durability": qos_label(publisher_ep.qos_profile.durability, "durability")}
            requested = {"reliability": qos_label(subscriber_ep.qos_profile.reliability, "reliability"),
                         "durability": qos_label(subscriber_ep.qos_profile.durability, "durability")}
            _check_qos_compatible(offered, requested, self.config["initialization"]["topic"])
            returncode = publisher.wait(timeout=float(gate.get("publisher_timeout_s", 15)))
        except Exception:
            publisher.terminate()
            publisher.wait(timeout=2)
            raise
        if returncode != 0:
            raise RuntimeError(f"ros2 topic pub failed with {returncode}; see {log}")
        return {"command": command[:-1], "message_sha256": hashlib.sha256(
            json.dumps(pose, sort_keys=True, separators=(",", ":")).encode()).hexdigest(),
                "returncode": returncode, "log": str(log), "publisher": expected_pub,
                "offered_qos": offered, "requested_qos": requested}

    def run(self, player: subprocess.Popen[str], stack: subprocess.Popen[str],
            qos_report: dict[str, Any]) -> dict[str, Any]:
        timeout = float(self.config.get("discovery_timeout_s", 60))
        self.spin_until(lambda: "/rosbag2_player" in self._names(), timeout, "rosbag2 player node")
        clock_topic = self.config.get("clock_topic", "/clock")
        self.spin_until(lambda: len(self._endpoints(clock_topic, publisher=True)) == 1,
                        timeout, "unique rosbag2 /clock publisher discovery")
        publishers = self._endpoints(clock_topic, publisher=True)
        if (len(publishers) != 1 or publishers[0].node_name != "rosbag2_player" or
                publishers[0].node_namespace != "/"):
            raise RuntimeError(f"expected unique player /clock source, observed {[p.node_name for p in publishers]}")
        init_topic = self.config["initialization"]["topic"]
        init_mode = self.config["initialization"].get("mode", "bag")
        native_init = init_mode in {"native", "topic_pub"}
        generated_clock = self.config["runtime_contract"].get("clock_source", "recorded") == "rosbag_player"
        if not generated_clock:
            _check_topic_types(clock_topic, self.audit["topic_types"][clock_topic], publishers)
        if not native_init:
            self.spin_until(lambda: any(ep.node_name == "rosbag2_player" for ep in
                                        self._endpoints(init_topic, publisher=True)),
                            timeout, "rosbag2 initialization publisher discovery")
            init_publishers = [ep for ep in self._endpoints(init_topic, publisher=True)
                               if ep.node_name == "rosbag2_player"]
            if (len(init_publishers) != 1 or len(self._endpoints(init_topic, publisher=True)) != 1 or
                    init_publishers[0].node_namespace != "/"):
                raise RuntimeError("bag player did not create exactly one initialization publisher")
            _check_topic_types(init_topic, self.audit["topic_types"][init_topic], init_publishers)
            init_qos = init_publishers[0].qos_profile
            if qos_label(init_qos.reliability, "reliability") != "RELIABLE" or \
                    qos_label(init_qos.durability, "durability") != "TRANSIENT_LOCAL":
                raise RuntimeError("bag initialization publisher QoS is not reliable/transient-local")
        sensor_publisher_qos = {}
        for topic in _qos_checked_topics(self.config):
            self.spin_until(lambda topic=topic: any(ep.node_name == "rosbag2_player" and
                                                    ep.node_namespace == "/" for ep in
                                                    self._endpoints(topic, publisher=True)),
                            timeout, f"rosbag2 publisher discovery for {topic}")
            publishers = [ep for ep in self._endpoints(topic, publisher=True)
                          if ep.node_name == "rosbag2_player" and ep.node_namespace == "/"]
            if len(publishers) != 1 or len(self._endpoints(topic, publisher=True)) != 1:
                raise RuntimeError(f"expected one bag publisher for required sensor {topic}, found {len(publishers)}")
            _check_topic_types(topic, self.audit["topic_types"][topic], publishers)
            profile = publishers[0].qos_profile
            offered = {"reliability": qos_label(profile.reliability, "reliability"),
                       "durability": qos_label(profile.durability, "durability")}
            sensor_publisher_qos[topic] = offered
            for requested in qos_report[topic]:
                _check_qos_compatible(offered, requested, topic)
        internal_contracts = self.config.get("internal_topic_checks", {})
        if internal_contracts:
            pending_external_init = (self.config["initialization"].get("mode") == "topic_pub")
            self.spin_until(lambda: all(
                any(f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == contract["publisher"]
                    for ep in self._endpoints(topic, publisher=True)) and
                any(f"{ep.node_namespace.rstrip('/')}/{ep.node_name}" == contract["subscriber"]
                    for ep in self._endpoints(topic))
                for topic, contract in internal_contracts.items()
                if not (pending_external_init and topic == init_topic)), timeout,
                "configured internal matcher-to-ESKF topics")
        internal_qos = self._check_internal_topics()
        additional_inputs = self._check_additional_inputs(timeout)
        if stack.poll() is not None or player.poll() is not None:
            raise RuntimeError("stack or bag player exited before pre-roll")
        if not self.play_next.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("rosbag2 play_next control service unavailable")
        if init_mode == "topic_pub" and not self.burst.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("rosbag2 burst control service unavailable")
        paused = self._call(self.is_paused, self._IsPaused.Request(), 5.0, "player is_paused")
        if not paused.paused:
            raise RuntimeError("player failed to start paused")

        rows = self.audit["rows"]
        native_init = init_mode in {"native", "topic_pub"}
        init_index = None if native_init else int(self.audit["init_index"])
        expected = {topic: 0 for topic in self.config.get("diagnostic_source_map", {})}
        batch_size = int(self.config.get("pre_roll_batch_size", 64))
        batch = 0
        if native_init:
            init_gate = self.config["native_initialization"]
            preinit_count_tolerance = (self.config.get("pre_init_receive_tolerance", {})
                                       if init_mode == "topic_pub" else None)
            start_record = self.audit["first_record_ns"]
            max_record = start_record + int(init_gate["max_warmup_ns"])
            external_published = False
            delivery_index = (topic_pub_delivery_index(rows, int(init_gate["pose_header_ns"]))
                              if init_mode == "topic_pub" else None)
            index = 0
            while index < len(rows):
                burst_count = (topic_pub_burst_count(index, delivery_index, batch_size)
                               if delivery_index is not None else 0)
                if burst_count:
                    last_record_ns = rows[index + burst_count - 1][0]
                    if last_record_ns > max_record:
                        raise RuntimeError("native initialization did not occur inside bounded warmup: "
                                           f"last_record_ns={last_record_ns}, limit_ns={max_record}")
                    request = self._Burst.Request()
                    request.num_messages = burst_count
                    response = self._call(self.burst, request, 30.0, "native-init burst")
                    if response.actually_burst != burst_count:
                        raise RuntimeError(f"player burst delivered {response.actually_burst}/{burst_count} events")
                    for _, topic, _ in rows[index:index + burst_count]:
                        if topic in expected:
                            expected[topic] += 1
                    self._wait_counts(expected, float(self.config.get("sensor_barrier_timeout_s", 10)),
                                      preinit_count_tolerance)
                    self.rclpy.spin_once(self.node, timeout_sec=0.001)
                    if stack.poll() is not None:
                        raise RuntimeError("localization stack exited during native initialization")
                    index += burst_count
                    continue
                record_ns, topic, _ = rows[index]
                if record_ns > max_record:
                    raise RuntimeError(f"native initialization did not occur inside bounded warmup: "
                                       f"last_record_ns={record_ns}, limit_ns={max_record}")
                response = self._call(self.play_next, self._PlayNext.Request(), 10.0, "native-init play_next")
                if not response.success:
                    raise RuntimeError(f"player refused native-init event {index}")
                if topic in expected:
                    expected[topic] += 1
                    batch += 1
                if batch >= batch_size:
                    self._wait_counts(expected, float(self.config.get("sensor_barrier_timeout_s", 10)),
                                      preinit_count_tolerance)
                    batch = 0
                self.rclpy.spin_once(self.node, timeout_sec=0.001)
                if stack.poll() is not None:
                    raise RuntimeError("localization stack exited during native initialization")
                if init_mode == "topic_pub" and not external_published and self.clock_ns is not None and \
                        self.clock_ns >= int(init_gate["pose_header_ns"]):
                    age_ns = self.clock_ns - int(init_gate["pose_header_ns"])
                    limit_ns = int(self.config["initialization"]["max_clock_header_age_ns"])
                    if age_ns > limit_ns:
                        raise RuntimeError(f"ROS /clock passed source EKF pose Header by {age_ns} ns; "
                                           f"production limit is {limit_ns} ns")
                    self.external_init_delivery_index = index
                    self.external_pre_init_counts = dict(expected)
                    self.external_init_publisher = self._publish_external_initial_pose()
                    external_published = True
                if self.diag.get("eskf_localizer/state", {}).get("initialized") == "true":
                    init_index = index
                    break
                index += 1
            if init_index is None:
                raise RuntimeError("ESKF did not initialize inside bounded warmup")
            self._wait_counts(expected, float(self.config.get("sensor_barrier_timeout_s", 10)),
                              preinit_count_tolerance)
            init_log = self._wait_init(float(init_gate.get("event_timeout_s", 15)))
            assert self.native_init_details is not None
            if self.native_init_details["pose_age_ms"] > float(init_gate.get("max_pose_age_ms", 500.0)):
                raise RuntimeError(f"native initialization pose age exceeds production bound: "
                                   f"{self.native_init_details['pose_age_ms']} ms")
            required = set(self.config.get("required_sensor_topics", []))
            missing_init_map = required - set(self.config.get("diagnostic_source_map", {}))
            if missing_init_map:
                raise RuntimeError(f"native initialization delivery is not counted for {sorted(missing_init_map)}")
            qualified_pre_init_counts = (self.external_pre_init_counts
                                         if init_mode == "topic_pub" else expected)
            for topic, minimum in self.config["pre_init_min_counts"].items():
                if topic in required and qualified_pre_init_counts.get(topic, 0) < int(minimum):
                    raise RuntimeError(f"native initialization lacks pre-init delivery for {topic}: "
                                       f"{qualified_pre_init_counts.get(topic, 0)} < {minimum}")
            histories = {topic: [] for topic in required - set(self.config.get("headerless_sensor_topics", []))}
            history_end = preinit_history_end(init_mode, self.external_init_delivery_index, init_index)
            for _, topic, header_ns in rows[:history_end]:
                if topic in histories and header_ns is not None:
                    histories[topic].append(header_ns)
            self.audit["sensor_header_history"] = _check_header_history(
                self.config, self.native_init_details["pose_header_ns"], histories)
            self.audit["init"] = {"mode": init_mode, "topic": init_topic,
                                   "header_ns": self.native_init_details["pose_header_ns"],
                                   "record_ns": rows[init_index][0], "frame_id": "map",
                                   "payload_sha256": self.audit["init"].get("payload_sha256"),
                                   "source_topic": self.audit["init"].get("source_topic"),
                                   "source_record_ns": self.audit["init"].get("source_record_ns")}
        else:
            for index, (_, topic, _) in enumerate(rows[:init_index]):
                response = self._call(self.play_next, self._PlayNext.Request(), 10.0, "player play_next")
                if not response.success:
                    raise RuntimeError(f"player refused pre-initialization event {index}")
                if topic in expected:
                    expected[topic] += 1
                    batch += 1
                if batch >= batch_size:
                    self._wait_counts(expected, float(self.config.get("sensor_barrier_timeout_s", 10)))
                    batch = 0
                if stack.poll() is not None:
                    raise RuntimeError("ESKF process exited during pre-roll")
            self._wait_counts(expected, float(self.config.get("sensor_barrier_timeout_s", 10)))
            self.spin_until(lambda: self.clock_ns is not None and self.clock_ns >= self.init_header,
                            float(self.config.get("initialization_timeout_s", 15)),
                            "ROS /clock reaches the original initialization Header")
            clock_age_limit = int(self.config["initialization"]["max_clock_header_age_ns"])
            if self.clock_ns - self.init_header > clock_age_limit:
                raise RuntimeError(f"live /clock passed initialization Header by {self.clock_ns - self.init_header} ns; "
                                   f"production limit is {clock_age_limit} ns")
            if not self._call(self.play_next, self._PlayNext.Request(), 10.0, "player initialization step").success:
                raise RuntimeError("player refused initialization event")
            init_log = self._wait_init(float(self.config.get("initialization_timeout_s", 15)))
        paused = self._call(self.is_paused, self._IsPaused.Request(), 5.0, "player is_paused after init")
        if not paused.paused:
            raise RuntimeError("player was not paused after initialization event")
        self._call(self.toggle, self._TogglePaused.Request(), 5.0, "player resume")
        paused_after_resume = self._call(self.is_paused, self._IsPaused.Request(), 5.0,
                                         "player is_paused after resume")
        if paused_after_resume.paused:
            raise RuntimeError("rosbag2 toggle service returned but the player remains paused")

        # Activation requires live sensor freshness, so request it only after the
        # same rosbag player has resumed its original /clock and sensor stream.
        # The production SetBool service persists the request until healthy.
        activation_result = None
        if self.activation_cfg:
            request = self._SetBool.Request()
            request.data = bool(self.activation_cfg.get("data", True))
            response = self._call(self.activation_client, request,
                                  float(self.activation_cfg.get("timeout_s", 15)),
                                  f"native activation {self.activation_cfg['name']}")
            if not response.success:
                raise RuntimeError(f"native activation rejected: {response.message}")
            self.spin_until(lambda: self.diag.get("eskf_localizer/state", {}).get(
                "publication_active") == "true",
                float(self.activation_cfg.get("timeout_s", 15)),
                "native ESKF publication activation")
            activation_state = self.diag.get("eskf_localizer/state", {})
            activation_result = {"service": self.activation_cfg["name"],
                                 "response_success": bool(response.success),
                                 "response_message": response.message,
                                 "publication_active": activation_state.get("publication_active"),
                                 "activation": activation_state.get("activation"),
                                 "activation_requested": activation_state.get("activation_requested"),
                                 "observed_active_clock_ns": self.clock_ns}

        deadline = time.monotonic() + float(self.config.get("playback_timeout_s", 900))
        while player.poll() is None and time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if stack.poll() is not None:
                raise RuntimeError("ESKF process exited during continuous playback")
            if self.map_switch_cfg and self.map_switch_result is None and self.clock_ns is not None and \
                    self.clock_ns >= int(self.map_switch_cfg["target_clock_ns"]):
                target = int(self.map_switch_cfg["target_clock_ns"])
                observed = int(self.clock_ns)
                lateness = observed - target
                allowed = int(self.map_switch_cfg.get("max_clock_lateness_ns", 50000000))
                if lateness < 0 or lateness > allowed:
                    raise RuntimeError(f"map-switch clock barrier lateness {lateness} ns exceeds {allowed} ns")
                pause_response = self._call(self.toggle, self._TogglePaused.Request(), 5.0,
                                            "pause player at FA12 map-switch barrier")
                paused = self._call(self.is_paused, self._IsPaused.Request(), 5.0,
                                    "verify player paused at FA12 map-switch barrier")
                if not paused.paused:
                    raise RuntimeError("rosbag2 player did not pause at FA12 map-switch barrier")
                if not self.map_switch_client.wait_for_service(timeout_sec=30.0):
                    raise RuntimeError("FA12 NDT map-switch service unavailable")
                switched = self._call(self.map_switch_client, self._Trigger.Request(), 30.0,
                                      "native NDT Map-B switch")
                if not switched.success:
                    raise RuntimeError(f"native NDT map switch rejected: {switched.message}")
                self.map_switch_result = {"target_clock_ns": target, "observed_clock_ns": observed,
                    "clock_lateness_ns": lateness, "player_pause": bool(paused.paused),
                    "service": self.map_switch_cfg["service"], "service_message": switched.message}
                (self.run_dir / "map_switch.json").write_text(json.dumps(self.map_switch_result, indent=2)+"\n")
                self._call(self.toggle, self._TogglePaused.Request(), 5.0,
                           "resume player after FA12 map switch")
                resumed = self._call(self.is_paused, self._IsPaused.Request(), 5.0,
                                     "verify player resumed after FA12 map switch")
                if resumed.paused:
                    raise RuntimeError("rosbag2 player remained paused after FA12 map switch")
        if player.poll() is None:
            raise RuntimeError("bag player failed to reach EOF within configured time")
        if player.returncode != 0:
            raise RuntimeError(f"bag player exited with {player.returncode}")
        if self.map_switch_cfg and self.map_switch_result is None:
            raise RuntimeError("playback completed without reaching the required FA12 map-switch barrier")
        if self.clock_backwards:
            raise RuntimeError(f"ROS /clock moved backwards {self.clock_backwards} times")
        self._wait_counts(self.audit["total_counts"],
                          float(self.config.get("completion_barrier_timeout_s", 30)))
        self.spin_until(lambda: self.clock_ns is not None and self.clock_ns >=
                        self.audit["last_record_ns"] - int(self.config.get("clock_eof_tolerance_ns", 100_000_000)),
                        float(self.config.get("completion_barrier_timeout_s", 30)), "final /clock")
        internal_counts = {}
        for source, minimum in self.config.get("internal_source_min_counts", {}).items():
            row = self.diag.get(f"eskf_localizer/receive/{source}", {})
            received = int(row.get("received", 0))
            internal_counts[source] = received
            if received < int(minimum):
                raise RuntimeError(f"internal input {source} received {received}, below required {minimum}")
        output_gaps = [b[0] - a[0] for a, b in zip(self.output_samples, self.output_samples[1:])]
        output_latencies = sorted((clock - header) / 1e6 for header, clock, _ in self.output_samples
                                  if clock is not None)
        def percentile(values: list[float], p: float) -> float | None:
            if not values: return None
            return values[min(len(values) - 1, int(math.ceil(p * len(values))) - 1)]
        output_trace_path = None
        if self.config.get("output_topic") and self.output_samples:
            output_trace_path = self.run_dir / "output_trace.csv"
            with output_trace_path.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("header_ns", "clock_ns_at_receive", "steady_time_ns"))
                writer.writerows(self.output_samples)
            minimum = int(self.config.get("output_min_samples", 1))
            if len(self.output_samples) < minimum:
                raise RuntimeError(f"formal ESKF output samples {len(self.output_samples)} below {minimum}")
        return {
            "status": "PASS", "domain_id": self.domain_id, "init": self.audit["init"],
            "init_index": init_index, "native_init_log": init_log,
            "initialization_delivery_index": self.external_init_delivery_index,
            "pre_init_receive_counts_at_delivery": self.external_pre_init_counts,
            "short_window": {key: self.audit[key] for key in (
                "record_window_start_ns", "record_window_end_ns", "first_record_ns",
                "last_record_ns", "selected_duration_ns", "selected_event_count")},
            "event_order": {"init_index": init_index,
                            "barrier_clock_index": ("rosbag2_player_generated" if generated_clock else
                                max(i for i, row in enumerate(rows[:init_index])
                                    if row[1] == self.config.get("clock_topic", "/clock")))},
            "native_init_details": self.native_init_details,
            "external_init_publisher": self.external_init_publisher,
            "native_init_sensor_header_history": self.audit.get("sensor_header_history"),
            "native_initialized": self.diag.get("eskf_localizer/state", {}).get("initialized"),
            "native_activation": activation_result,
            "final_native_state": self.states[-1] if self.states else None,
            "pre_init_receive_counts": expected, "final_receive_counts": self._counts(),
            "expected_total_counts": self.audit["total_counts"],
            "clock_first_ns": self.clock_first_ns, "clock_final_ns": self.clock_ns,
            "clock_observed_count": self.clock_count, "clock_backwards": self.clock_backwards,
            "output_topic": self.config.get("output_topic"),
            "output_sample_count": len(self.output_samples),
            "output_header_first_ns": self.output_samples[0][0] if self.output_samples else None,
            "output_header_last_ns": self.output_samples[-1][0] if self.output_samples else None,
            "output_header_average_hz": (len(self.output_samples) * 1e9 /
                (self.output_samples[-1][0] - self.output_samples[0][0])
                if len(self.output_samples) > 1 and
                self.output_samples[-1][0] > self.output_samples[0][0] else None),
            "output_header_max_gap_ns": max(output_gaps) if output_gaps else None,
            "output_clock_minus_header_ms_p50": percentile(output_latencies, 0.50),
            "output_clock_minus_header_ms_p95": percentile(output_latencies, 0.95),
            "output_clock_minus_header_ms_p99": percentile(output_latencies, 0.99),
            "output_clock_minus_header_ms_max": max(output_latencies) if output_latencies else None,
            "output_trace": str(output_trace_path) if output_trace_path else None,
            "qos_subscriptions": qos_report, "continuous_playback_complete": True,
            "sensor_publisher_qos": sensor_publisher_qos, "additional_input_qos": additional_inputs,
            "internal_topic_qos": internal_qos, "internal_receive_counts": internal_counts,
            "map_switch": self.map_switch_result,
            "player_returncode": player.returncode,
        }


# The historical production EKF adapter injects a separate, non-ESKF coordinator.
_NATIVE_COORDINATOR = ReplayCoordinator


def _set_dotted(mapping: dict[str, Any], key: str, value: str) -> None:
    # ROS parameter names may contain dots; these YAML files store that full
    # parameter name as a literal key rather than nested maps.
    mapping[key] = value


def load_config(path: Path) -> dict[str, Any]:
    document = yaml.safe_load(path.read_text())
    parent = document.pop("extends", None)
    if parent is None:
        return document
    base = load_config((path.parent / parent).resolve())
    def merge(left: dict[str, Any], right: dict[str, Any]) -> dict[str, Any]:
        result = dict(left)
        for key, value in right.items():
            if isinstance(value, dict) and isinstance(result.get(key), dict):
                result[key] = merge(result[key], value)
            else:
                result[key] = value
        return result
    return merge(base, document)


def _flatten_parameters(values, prefix=""):
    for name, value in values.items():
        if isinstance(value, dict):
            yield from _flatten_parameters(value, prefix + name + ".")
        else:
            yield prefix + name, value


def _prepare_parameters(config: dict[str, Any], run_dir: Path) -> Path | None:
    source = config.get("parameter_file")
    if not source:
        return None
    source_path = Path(source).resolve()
    doc = yaml.safe_load(source_path.read_text())
    for key, relative in config.get("trace_parameter_overrides", {}).items():
        _set_dotted(doc["/**"]["ros__parameters"], key, str((run_dir / relative).resolve()))
    for key, value in config.get("parameter_overrides", {}).items():
        _set_dotted(doc["/**"]["ros__parameters"], key, value)
    if "runtime_contract" in config:
        for key, value in _flatten_parameters(doc["/**"]["ros__parameters"]):
            if key.startswith("research.") and key.endswith("_path") and value:
                path = Path(value).resolve()
                if not path.is_relative_to(run_dir.resolve()) or path.exists():
                    raise RuntimeError(f"refusing to overwrite an existing or non-run-local trace: {key}={path}")
    target = run_dir / "parameters.yaml"
    target.write_text(yaml.safe_dump(doc, sort_keys=False))
    return target


def _required_open_trace_paths(run_dir: Path, trace_overrides: dict[str, str]) -> dict[str, Path]:
    """Resolve run-local trace outputs that must be opened before playback starts."""
    paths = {name: (run_dir / relative).resolve() for name, relative in trace_overrides.items()}
    shadow = paths.get("research.native_shadow_path")
    if shadow is not None:
        paths["research.native_shadow_path.events"] = Path(str(shadow) + ".events.csv")
    return paths


def _verify_open_trace_paths(run_dir: Path, trace_overrides: dict[str, str], opened_fds: set[Path]) -> dict[str, str]:
    """Fail before bag playback unless every configured native trace is open."""
    resolved = _required_open_trace_paths(run_dir, trace_overrides)
    missing = [f"{name}={path}" for name, path in resolved.items()
               if not path.is_file() or path.resolve() not in opened_fds]
    if missing:
        raise RuntimeError("native ESKF did not open required run traces: " + "; ".join(missing))
    return {name: str(path) for name, path in resolved.items()}


def _load_final_vector(path: Path, columns: list[str]) -> list[float]:
    if not path.is_file():
        raise RuntimeError(f"final result trace missing: {path}")
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise RuntimeError(f"final result trace is empty: {path}")
    result = [float(rows[-1][column]) for column in columns]
    if any(not (value == value and abs(value) != float("inf")) for value in result):
        raise RuntimeError("final result trace contains NaN/Inf")
    return result


def _load_numeric_trace(path: Path, columns: list[str] | None = None) -> tuple[list[str], list[list[float]], list[str]]:
    if not path.is_file():
        raise RuntimeError(f"result trace missing: {path}")
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames:
            raise RuntimeError(f"result trace has no header: {path}")
        time_column = ("state_header_ns" if "state_header_ns" in reader.fieldnames else
                       "stamp_ns" if "stamp_ns" in reader.fieldnames else "timestamp_ns")
        if time_column not in reader.fieldnames:
            raise RuntimeError(f"result trace has no timestamp column: {path}")
        rows = list(reader)
        if columns is None:
            metadata = {time_column, "ros_now_ns", "steady_time_ns"}
            columns = [name for name in reader.fieldnames if name not in metadata]
        if not set(columns).issubset(reader.fieldnames):
            raise RuntimeError(f"result trace lacks required columns {columns}: {reader.fieldnames}")
    if not rows:
        raise RuntimeError(f"result trace is empty: {path}")
    stamps = [row[time_column] for row in rows]
    numeric = []
    for row in rows:
        values = [float(row[column]) for column in columns]
        if any(not (value == value and abs(value) != float("inf")) for value in values):
            raise RuntimeError(f"result trace contains NaN/Inf: {path}")
        numeric.append(values)
    if any(int(b) <= int(a) for a, b in zip(stamps, stamps[1:])):
        raise RuntimeError(f"result trace timestamps are not strictly increasing: {path}")
    return stamps, numeric, list(columns)


def _trace_repeatability(traces: list[tuple[list[str], list[list[float]], list[str]]],
                         tolerance: float) -> dict[str, Any]:
    reference_stamps, reference_values, columns = traces[0]
    row_counts = [len(stamps) for stamps, _, _ in traces]
    if any(stamps != reference_stamps for stamps, _, _ in traces[1:]):
        return {"repeatable": False, "reason": "state trace timestamps differ",
                "row_counts": row_counts, "max_state_delta": None}
    if any(names != columns for _, _, names in traces[1:]):
        return {"repeatable": False, "reason": "state trace columns differ",
                "row_counts": row_counts, "max_state_delta": None}
    max_delta, max_location = 0.0, None
    first_divergence = None
    for run_index, (_, values, _) in enumerate(traces[1:], start=2):
        for row, vector in enumerate(values):
            for column, value in enumerate(vector):
                delta = abs(value - reference_values[row][column])
                if delta > tolerance and first_divergence is None:
                    first_divergence = {"run_index": run_index, "row": row,
                                        "state_header_ns": reference_stamps[row],
                                        "column": columns[column], "delta": delta}
                if delta > max_delta:
                    max_delta = delta
                    max_location = {"run_index": run_index, "row": row,
                                    "state_header_ns": reference_stamps[row],
                                    "column": columns[column], "delta": delta}
    groups = {"position": ("px", "py", "pz"), "velocity": ("vx", "vy", "vz"),
              "attitude_components": ("qx", "qy", "qz", "qw"),
              "gyro_bias": ("bgx", "bgy", "bgz"), "accel_bias": ("bax", "bay", "baz"),
              "covariance_P": ()}
    group_max = {}
    for group, names in groups.items():
        indices = [columns.index(name) for name in names if name in columns]
        if group == "covariance_P": indices = [i for i, name in enumerate(columns) if name.startswith("P")]
        group_max[group] = max((abs(values[row][i] - reference_values[row][i])
                                for _, values, _ in traces[1:] for row in range(len(values))
                                for i in indices), default=0.0)
    q_names = ("qx", "qy", "qz", "qw")
    if all(name in columns for name in q_names):
        qi = [columns.index(name) for name in q_names]
        attitude_max = 0.0
        for _, values, _ in traces[1:]:
            for row, vector in enumerate(values):
                qa = vector[qi[0]:qi[-1] + 1]
                qb = reference_values[row][qi[0]:qi[-1] + 1]
                na = math.sqrt(sum(v * v for v in qa))
                nb = math.sqrt(sum(v * v for v in qb))
                dot = abs(sum(a * b for a, b in zip(qa, qb)) / max(na * nb, 1e-300))
                attitude_max = max(attitude_max, 2.0 * math.acos(max(-1.0, min(1.0, dot))))
        group_max["SO3_geodesic_rad"] = attitude_max
    return {"repeatable": max_delta <= tolerance,
            "reason": None if max_delta <= tolerance else "state trajectory differs beyond tolerance",
            "row_counts": row_counts, "max_state_delta": max_delta,
            "max_delta_location": max_location, "first_divergence": first_divergence,
            "group_max_delta": group_max, "timestamp_count": len(reference_stamps),
            "trace_tolerance": tolerance}


def _run_once(config: dict[str, Any], output: Path, run_index: int,
              audit: dict[str, Any]) -> dict[str, Any]:
    run_dir = output / f"run_{run_index:02d}"
    run_dir.mkdir(parents=True, exist_ok=False)
    (run_dir / "ros_home").mkdir()
    (run_dir / "ros_log").mkdir()
    param = _prepare_parameters(config, run_dir)
    domain = int(config.get("domain_base", 180)) + run_index - 1
    if not 0 <= domain <= 232:
        raise RuntimeError(f"ROS_DOMAIN_ID outside CycloneDDS supported range: {domain}")
    env = os.environ.copy()
    env.update({"ROS_DOMAIN_ID": str(domain), "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_HOME": str(run_dir / "ros_home"),
                "ROS_LOG_DIR": str(run_dir / "ros_log"), "RCUTILS_COLORIZED_OUTPUT": "0"})
    # The coordinator uses rclpy in this process while the stack/player use
    # subprocesses. Isolating only the children leaves the coordinator in the
    # caller's domain and makes discovery nondeterministic or impossible.
    parent_ros_env = {key: os.environ.get(key) for key in (
        "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_AUTOMATIC_DISCOVERY_RANGE",
        "ROS_HOME", "ROS_LOG_DIR", "RCUTILS_COLORIZED_OUTPUT")}
    os.environ.update({key: env[key] for key in parent_ros_env})
    command = [str(item).replace("${param_file}", str(param or "")).replace("${run_dir}", str(run_dir))
               for item in config["stack_command"]]
    if param is None and any("${param_file}" in item for item in config["stack_command"]):
        raise RuntimeError("stack_command requires ${param_file} but no parameter_file was configured")
    stack_log_path = run_dir / "stack.log"
    player_log_path = run_dir / "player.log"
    stack_log = stack_log_path.open("w")
    player_log = player_log_path.open("w")
    stack = player = coordinator = None
    status, error = "NOT_RUN", None
    live = {"status": "NOT_RUN"}
    try:
        stack = subprocess.Popen(command, env=env, stdout=stack_log, stderr=subprocess.STDOUT,
                                 start_new_session=True, text=True)
        coordinator = ReplayCoordinator(config, run_dir, domain, audit, stack_log_path)
        timeout = float(config.get("discovery_timeout_s", 60))
        coordinator.spin_until(lambda: config["expected_node"] in coordinator._names(), timeout,
                               f"node discovery {config['expected_node']}")
        required_stack_nodes = _required_stack_nodes(config)
        if required_stack_nodes:
            coordinator.spin_until(lambda: required_stack_nodes.issubset(coordinator._names()), timeout,
                                   f"all required stack nodes {sorted(required_stack_nodes)}")
        coordinator.spin_until(coordinator._subscriptions_visible, timeout,
                               "all configured ESKF subscriptions")
        if isinstance(coordinator, _NATIVE_COORDINATOR) or "runtime_contract" in config:
            contract = config["runtime_contract"]
            coordinator.spin_until(lambda: set(contract["parameters"]) <= coordinator._names(),
                                   timeout, "pinned stack node discovery")
            pids = _check_loaded_files(contract["loaded_files"], stack.pid,
                                       contract.get("loaded_file_consumers", {}))
            live["mapped_pids"] = pids
            live.update(coordinator._check_stack(param, timeout))
            # Trace headers may be buffered; open file descriptors prove the runtime
            # accepted every requested diagnostic path before the bag can advance.
            fds = Path("/proc") / str(pids["eskf_node"]) / "fd"
            opened = {fd.resolve() for fd in fds.iterdir()}
            live["open_traces"] = _verify_open_trace_paths(
                run_dir, config["trace_parameter_overrides"], opened)
        qos_report = coordinator._check_subscriptions()
        coordinator._check_sim_time()
        if coordinator._endpoints(config.get("clock_topic", "/clock"), publisher=True):
            raise RuntimeError("a /clock publisher already exists before playback")
        qos_override = Path(config["qos_override_file"]).resolve()
        if not qos_override.is_file():
            raise RuntimeError(f"QoS override file not found: {qos_override}")
        live["status"] = "PASS" if "mapped_pids" in live else "PRODUCTION_EKF_ADAPTER"
        player_command = ["ros2", "bag", "play", audit["bag_path"], "--start-paused",
                          "--disable-keyboard-controls", "--rate", str(config.get("rate", 1.0)),
                          "--wait-for-all-acked",
                          str(config.get("wait_for_all_acked_ms", 1000)),
                          "--qos-profile-overrides-path", str(qos_override)]
        offset_ns = checked_player_start_offset_ns(config, Path(audit["bag_path"]))
        if offset_ns:
            player_command.extend(["--start-offset", format(offset_ns / 1e9, ".9f")])
        if config["runtime_contract"].get("clock_source", "recorded") == "rosbag_player":
            player_command.extend(["--clock", str(config.get("clock_publish_hz", 200))])
        player_command.extend(["--topics", *config["topics"]])
        player = subprocess.Popen(player_command, env=env, stdout=player_log,
                                  stderr=subprocess.STDOUT, start_new_session=True, text=True)
        result = coordinator.run(player, stack, qos_report)
        result.update({"stack_preflight": live, "run_index": run_index, "run_dir": str(run_dir), "stack_command": command,
                       "player_command": player_command, "parameter_file": str(param) if param else None,
                       "expected_stack_nodes": sorted(required_stack_nodes),
                       "parameter_source_sha256": sha256(Path(config["parameter_file"]).resolve())
                       if config.get("parameter_file") else None})
        (run_dir / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        status = "PASS"
        return result
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        failure = {"status": "NOT_RUN", "stack_preflight": live, "run_index": run_index,
            "run_dir": str(run_dir), "reason": error, "stack_command": command,
            "input_audit": {key: value for key, value in audit.items() if key != "rows"},
            "expected_total_counts": audit["total_counts"],
            "player_command": player_command if player is not None else None}
        if coordinator is not None:
            failure["native_receive_counts_at_failure"] = coordinator._counts()
            failure["native_diagnostics_at_failure"] = coordinator.diag
            failure["ros_clock_at_failure_ns"] = coordinator.clock_ns
            failure["player_returncode_at_failure"] = player.returncode if player is not None else None
        (run_dir / "result.json").write_text(json.dumps(failure, indent=2) + "\n")
        raise
    finally:
        # A Ctrl-C can shut down the rclpy context before this finally block.
        # Never let that secondary shutdown error skip cleanup of the isolated
        # stack and bag-player process groups.
        try:
            if coordinator is not None:
                coordinator.rclpy.shutdown()
        except Exception as shutdown_error:
            if error is None:
                error = f"rclpy shutdown: {type(shutdown_error).__name__}: {shutdown_error}"
        finally:
            for proc in (player, stack):
                if proc is not None and proc.poll() is None:
                    try:
                        os.killpg(proc.pid, signal.SIGINT)
                        proc.wait(timeout=10)
                    except (subprocess.TimeoutExpired, ProcessLookupError):
                        try:
                            os.killpg(proc.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
        stack_log.close()
        player_log.close()
        (run_dir / "run_status.json").write_text(json.dumps({"status": status, "error": error}, indent=2) + "\n")
        for key, value in parent_ros_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def qualify(config_path: Path, output: Path, runs: int, *, preflight_only: bool = False) -> dict[str, Any]:
    output.mkdir(parents=True, exist_ok=False)
    report: dict[str, Any] = {"status": "NOT_RUN", "runs_requested": runs,
                              "runs_passed": 0, "phase": "input_preflight",
                              "gates": {
                                  "input_and_initialization_qualification": {"status": "NOT_RUN"},
                                  "complete_short_window_replay": {"status": "NOT_RUN"},
                                  "multi_run_repeatability": {"status": "NOT_RUN"}}}
    try:
        config = load_config(config_path)
        mode = config.get("experiment_mode", "DIAGNOSTIC" if config.get("single_run_diagnostic", False) else "STRICT_REGRESSION")
        if mode not in {"STRICT_REGRESSION", "DIAGNOSTIC", "PERFORMANCE_VALIDATION"}:
            raise ValueError(f"unknown experiment_mode: {mode}")
        diagnostic = mode == "DIAGNOSTIC"
        if runs < 3 and not diagnostic:
            raise RuntimeError("replay qualification requires at least three independent runs")
        report["experiment_mode"] = mode
        tolerance = float(config.get("repeatability_tolerance", 1e-8))
        if not 0 <= tolerance <= 1e-6:
            raise RuntimeError("repeatability_tolerance must be finite and no looser than 1e-6")
        if runs < 1:
            raise ValueError("at least one run is required")
        native = ReplayCoordinator is _NATIVE_COORDINATOR
        report["source_identity"] = _source_identity()
        report["config_path"] = str(config_path.resolve())
        report["config_sha256"] = sha256(config_path)
        report["effective_config"] = config
        report["static_preflight"] = "NOT_RUN"
        if native:
            contract = _runtime_contract(config)
            report["verified_eskf_prefix"] = _verify_build(contract.get("loaded_files", {}))
            pinned = _file_snapshot(contract.get("artifacts", {}))
        source_audit = _read_bag(config)
        if native:
            _runtime_contract(config, source_audit)
        report["source_input_audit"] = {key: value for key, value in source_audit.items() if key != "rows"}
        certificate_path = config.get("prepared_input_certificate")
        if certificate_path:
            # Reuse a previously prepared barrier bag without copying and decoding
            # its full payload a second time. The certificate is accepted only
            # when the actual bag hash and init contract match the current input.
            certificate_path = Path(certificate_path).resolve()
            certificate = json.loads(certificate_path.read_text())
            expected_bag = Path(certificate["derived_bag"]).resolve()
            if Path(config["bag_path"]).resolve() != expected_bag:
                raise RuntimeError("prepared input certificate does not identify the configured bag")
            if certificate.get("status") not in {
                    "PREPARED_REUSED_AND_REQUALIFIED", "PASS", "CERTIFIED_REUSED_INPUT"}:
                raise RuntimeError("prepared input certificate has no passing qualification status")
            if certificate.get("selected_topic_payloads_unchanged") is not True or \
                    certificate.get("initialization_payload_unchanged") is not True:
                raise RuntimeError("prepared input certificate does not preserve selected payloads")
            if certificate.get("derived_bag_sha256") != source_audit["bag_sha256"]:
                raise RuntimeError("prepared input bag hash differs from its qualification certificate")
            if (int(certificate.get("record_window_start_ns", -1)) !=
                    source_audit["record_window_start_ns"] or
                    int(certificate.get("record_window_end_ns", -1)) !=
                    source_audit["record_window_end_ns"]):
                raise RuntimeError("prepared input time window differs from its qualification certificate")
            clock_age = int(certificate.get("initialization_clock_age_ns", -1))
            clock_limit = int(config["initialization"].get("max_clock_header_age_ns", -1))
            if clock_age < 0 or clock_limit < 0 or clock_age > clock_limit:
                raise RuntimeError("prepared initialization delivery clock violates the configured freshness contract")
            if certificate.get("initialization_payload_sha256") != source_audit["init"]["payload_sha256"] or \
                    int(certificate.get("initialization_header_ns", -1)) != source_audit["init"]["header_ns"]:
                raise RuntimeError("prepared input initialization does not match its certificate")
            if int(certificate.get("derived_record_ns", -1)) != source_audit["init"]["record_ns"]:
                raise RuntimeError("prepared initialization delivery record time differs from certificate")
            delay = source_audit["init"]["record_ns"] - source_audit["init"]["header_ns"]
            if (certificate.get("delivery_delay_ns") != delay or
                    abs(delay) > int(config["initialization"].get("max_delivery_delay_ns", 20_000_000))):
                raise RuntimeError("prepared initialization delay does not match the production delivery contract")
            prep_manifest = dict(certificate)
            prep_manifest.update({"status": "CERTIFIED_REUSED_INPUT",
                                  "qualification_certificate": str(certificate_path),
                                  "bag_hash_rechecked": True,
                                  "initialization_header_rechecked": True})
            derived_config, audit = config, source_audit
        report["static_preflight"] = "PASS" if native else "PRODUCTION_EKF_ADAPTER"
        if preflight_only:
            report["reason"] = "static inputs only; live stack, initialization and playback NOT_RUN"
            (output / "input_preflight.json").write_text(json.dumps(report, indent=2) + "\n")
            return report
        native_init = config["initialization"].get("mode", "bag") in {"native", "topic_pub"}
        if not certificate_path and not native_init:
            derived_config, prep_manifest = _prepare_barrier_bag(config, output, source_audit)
            audit = _read_bag(derived_config)
        elif native_init:
            derived_config, audit = config, source_audit
            prep_manifest = {"status": "NATIVE_INITIALIZATION_PENDING_RUNTIME",
                             "clock_source": source_audit["clock_source"],
                             "native_initializer": config.get("native_initialization", {})}
        report["prepared_input_manifest"] = prep_manifest
        audit_summary = {key: value for key, value in audit.items() if key != "rows"}
        audit_summary.update({"status": "PASS", "source_init_record_ns": source_audit["init"].get("record_ns"),
                              "source_init_header_ns": source_audit["init"].get("header_ns"),
                              "source_short_window": {key: source_audit[key] for key in (
                                  "first_record_ns", "last_record_ns", "selected_duration_ns",
                                  "selected_event_count", "record_window_start_ns", "record_window_end_ns")}})
        (output / "input_preflight.json").write_text(json.dumps(audit_summary, indent=2) + "\n")
        report.update({"phase": "short_window_playback", "input_preflight": audit_summary,
                       "prepared_input_manifest": prep_manifest})
        report["gates"]["input_and_initialization_qualification"] = {
            "status": "NOT_RUN" if native_init else "PASS", "window_start_ns": audit["record_window_start_ns"],
            "window_end_ns": audit["record_window_end_ns"],
            "pre_init_warmup_ns": audit["pre_init_warmup_ns"],
            "post_init_window_ns": audit["event_window_after_init_ns"],
            "pre_init_counts": audit["pre_init_counts"],
            "sensor_header_history": audit["sensor_header_history"],
            "clock_source": audit.get("clock_source", "recorded_bag_topic"),
            "clock_payload_age_ns": prep_manifest.get("initialization_clock_age_ns"),
            "production_clock_age_limit_ns": config["initialization"].get("max_clock_header_age_ns"),
            "reason": "native initializer has not run" if native_init else None}
        results = []
        vectors = []
        traces = []
        trajectory_data = []
        columns = config["result_columns"]
        for index in range(1, runs + 1):
            try:
                if native and (report["source_identity"] != _source_identity() or
                               _file_snapshot(pinned) != pinned):
                    raise RuntimeError("Git source or pinned artifact changed since preflight")
                result = _run_once(config, output, index, audit)
            except Exception:
                failed = output / f"run_{index:02d}" / "result.json"
                if failed.exists():
                    report.setdefault("short_window_runs", []).append(json.loads(failed.read_text()))
                raise
            results.append(result)
            report["short_window_runs"] = results
            rel = config["result_file"].replace("${run_dir}/", "")
            trace = output / f"run_{index:02d}" / rel
            vectors.append(_load_final_vector(trace, columns))
            stamps, trajectory, trace_columns = _load_numeric_trace(trace)
            if native:
                result["state_trace_coverage"] = _check_trace_coverage(trace, stamps, contract)
            report["runs_passed"] = len(results)
            if native_init:
                report["gates"]["input_and_initialization_qualification"].update({
                    "status": "PASS", "native_init": result.get("native_init_details"),
                    "sensor_header_history": result.get("native_init_sensor_header_history"),
                    "reason": None})
            trajectory_data.append((stamps, trajectory, trace_columns))
            trace_rows = len(stamps)
            traces.append({"path": str(trace), "sha256": sha256(trace), "rows": trace_rows,
                           "complete": trace_rows > 0})
        report["phase"] = "three_run_repeatability"
        reference = vectors[0]
        max_delta = max((abs(value - reference[i]) for vector in vectors[1:]
                         for i, value in enumerate(vector)), default=0.0)
        event_order = [item["event_order"] for item in results]
        receive_counts = [item["final_receive_counts"] for item in results]
        init_headers = [item["init"]["header_ns"] for item in results]
        init_hashes = [item["init"]["payload_sha256"] for item in results]
        activation_ok = all(not config.get("activation_service") or
                            (item.get("native_activation") or {}).get("publication_active") == "true"
                            for item in results)
        repeatable = (max_delta <= tolerance and len(set(init_headers)) == 1 and
                      len(set(init_hashes)) == 1 and all(order == event_order[0] for order in event_order) and
                      all(counts == audit["total_counts"] for counts in receive_counts) and
                      all(item["native_initialized"] == "true" and item["continuous_playback_complete"]
                          for item in results) and activation_ok and all(item["complete"] for item in traces))
        trajectory_check = _trace_repeatability(trajectory_data, tolerance)
        repeatable = repeatable and trajectory_check["repeatable"]
        report["gates"] = {
            "input_and_initialization_qualification": {
                "status": "PASS", "window_start_ns": audit["record_window_start_ns"],
                "window_end_ns": audit["record_window_end_ns"],
                "pre_init_warmup_ns": audit["pre_init_warmup_ns"],
                "post_init_window_ns": audit["event_window_after_init_ns"],
                "pre_init_counts": audit["pre_init_counts"],
                "sensor_header_history": audit["sensor_header_history"],
                "clock_source": audit.get("clock_source", "recorded_bag_topic"),
                "clock_payload_age_ns": prep_manifest.get("initialization_clock_age_ns"),
                "production_clock_age_limit_ns": config["initialization"].get("max_clock_header_age_ns")},
            "complete_short_window_replay": {
                "status": "PASS" if len(results) == runs and all(
                    item["continuous_playback_complete"] for item in results) else "NOT_RUN",
                "runs_completed": len(results), "runs_requested": runs,
                "input_counts_match": all(counts == audit["total_counts"] for counts in receive_counts),
                "native_activation_required": bool(config.get("activation_service")),
                "native_activation_passed": activation_ok},
            "multi_run_repeatability": {
                "status": "NOT_RUN" if runs == 1 else "PASS" if repeatable else "FAIL",
                "max_final_vector_delta": max_delta, "trajectory": trajectory_check,
                "initialization_headers_identical": len(set(init_headers)) == 1,
                "initialization_payloads_identical": len(set(init_hashes)) == 1,
                "per_run_input_counts_identical": all(counts == audit["total_counts"]
                                                        for counts in receive_counts)}}
        mode_status = ("DIAGNOSTIC_ONLY" if diagnostic else
                       "PERFORMANCE_PENDING_EVALUATION" if mode == "PERFORMANCE_VALIDATION" else
                       "PASS" if repeatable else "COMPLETED_NONDETERMINISTIC")
        report.update({"status": mode_status,
                       "init_header_ns": init_headers, "init_payload_sha256": init_hashes,
                       "event_order_by_run": event_order, "final_receive_counts_by_run": receive_counts,
                       "native_init_logs": [item["native_init_log"] for item in results],
                       "final_traces": traces, "final_result_columns": columns,
                       "final_result_vectors": vectors, "max_final_result_delta": max_delta,
                       "trajectory_repeatability": trajectory_check,
                       "repeatability_tolerance": tolerance, "repeatable": repeatable,
                       "performance_accuracy_evaluation_required": mode == "PERFORMANCE_VALIDATION",
                       "input_bag_sha256": audit["bag_sha256"]})
        if not repeatable and mode == "STRICT_REGRESSION":
            raise RuntimeError("three-run initialization, delivery, event order, trace, or final vector differs")
        return report
    except Exception as exc:
        if report.get("status") != "COMPLETED_NONDETERMINISTIC":
            report["status"] = "NOT_RUN"
        report["reason"] = f"{type(exc).__name__}: {exc}"
        if report["gates"]["input_and_initialization_qualification"]["status"] == "PASS":
            if report["gates"]["complete_short_window_replay"]["status"] != "PASS":
                report["gates"]["complete_short_window_replay"] = {
                    "status": "NOT_RUN", "runs_completed": report.get("runs_passed", 0),
                    "runs_requested": runs, "reason": report["reason"]}
            report["gates"]["multi_run_repeatability"].update(
                {"status": "FAIL" if report["status"] == "COMPLETED_NONDETERMINISTIC" else "NOT_RUN",
                 "reason": report["reason"]})
        else:
            report["gates"]["input_and_initialization_qualification"] = {
                "status": "NOT_RUN", "reason": report["reason"]}
        if report["phase"] == "input_preflight":
            (output / "input_preflight.json").write_text(json.dumps(report, indent=2) + "\n")
        raise
    finally:
        (output / "qualification.json").write_text(json.dumps(report, indent=2) + "\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--preflight-only", action="store_true",
                        help="verify static inputs and build only; do not prepare, launch or play")
    args = parser.parse_args()
    try:
        print(json.dumps(qualify(args.config.resolve(), args.output.resolve(), args.runs,
                                 preflight_only=args.preflight_only), indent=2))
        return 0
    except Exception as exc:
        print(f"NOT RUN: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
