#!/usr/bin/env python3
"""Extract lightweight I10-P2 Loop8 output tables and lifecycle statistics from MCAP."""
import csv
import json
import math
from collections import Counter
from pathlib import Path
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


TOPICS = {
    "/localization/pose_twist_fusion_filter/kinematic_state": "odom",
    "/localization/eskf/seed_odom": "seed",
    "/localization/ndt_pose": "ndt_pose",
    "/localization/lidar_match": "lidar_match",
    "/localization/eskf/lidar_observation": "lidar_observation",
    "/diagnostics": "diagnostics",
    "/clock": "clock",
    "/vectornav/raw/gps": "gps",
    "/vectornav/raw/gps2": "gps2",
    "/vectornav/raw/ins": "ins",
    "/sensor/kistler/measurement": "kistler",
    "/sensor/kistler/status": "kistler_status",
    "/vehicle/eav26_bsu/wheels_speed": "wheel",
    "/sensor/bosch/imu": "bosch_imu",
}


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def pose_row(kind, m):
    pose = m.pose.pose
    q = pose.orientation
    row = {"header_ns": stamp_ns(m.header), "frame_id": m.header.frame_id,
           "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
           "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w}
    if hasattr(m, "twist"):
        v = m.twist.twist.linear
        w = m.twist.twist.angular
        row.update(vx=v.x, vy=v.y, vz=v.z, wx=w.x, wy=w.y, wz=w.z)
    return row


def kvs(status):
    return {v.key: v.value for v in status.values}


def u8(value):
    if isinstance(value, bytes):
        return value[0] if value else 0
    return int(value)


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: analyze_ros_output.py <ros_outputs/loop8_first_lap> <analysis-dir>")
    bag_dir, out = map(Path, sys.argv[1:])
    out.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    available = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [t for t in TOPICS if t in available]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    types = {topic: get_message(available[topic]) for topic in topics}
    files, writers = {}, {}
    def write(kind, row):
        if kind not in writers:
            files[kind] = (out / f"{kind}.csv").open("w", newline="")
            writers[kind] = None
        if writers[kind] is None:
            writers[kind] = csv.DictWriter(files[kind], fieldnames=list(row))
            writers[kind].writeheader()
        writers[kind].writerow(row)

    counts = Counter()
    matches, lidar_diags, odom = [], [], []
    gps_quality = {"gps": Counter(), "gps2": Counter(), "ins_mode": Counter()}
    stamp_bounds = {}
    try:
        while reader.has_next():
            topic, data, recv_ns = reader.read_next()
            kind = TOPICS[topic]
            m = deserialize_message(data, types[topic])
            counts[kind] += 1
            if kind in ("odom", "seed", "ndt_pose"):
                row = pose_row(kind, m)
                if kind == "odom": odom.append((row["header_ns"], row["x"], row["y"], row.get("vx", 0), row.get("vy", 0)))
                write(kind, row)
                ns = row["header_ns"]
            elif kind == "lidar_match":
                row = {"header_ns": stamp_ns(m.pose.header), "observation_id": m.observation_id,
                       "frame_id": m.pose.header.frame_id, "backend": m.backend,
                       "matcher_valid": m.matcher_valid, "converged": m.converged,
                       "fitness_available": m.fitness_available, "fitness": m.fitness,
                       "score_available": m.score_available, "score": m.score,
                       "correspondences_available": m.correspondences_available,
                       "correspondences": m.correspondences}
                matches.append(row); write(kind, row); ns = row["header_ns"]
            elif kind in ("lidar_observation", "diagnostics"):
                ns = stamp_ns(m.header)
                for s in m.status:
                    values = kvs(s)
                    row = {"header_ns": ns, "frame_id": m.header.frame_id,
                           "name": s.name, "level": u8(s.level), "message": s.message,
                           "hardware_id": s.hardware_id, "values_json": json.dumps(values, sort_keys=True)}
                    if kind == "lidar_observation": lidar_diags.append(row)
                    write(kind, row)
            elif kind in ("gps", "gps2"):
                ns = stamp_ns(m.header)
                row = {"header_ns": ns, "frame_id": m.header.frame_id, "group_fields": m.group_fields,
                       "fix": m.fix, "numsats": m.numsats,
                       "lat": m.poslla.x, "lon": m.poslla.y, "alt": m.poslla.z,
                       "posu_x": m.posu.x, "posu_y": m.posu.y, "posu_z": m.posu.z,
                       "dop_g": m.dop.g, "dop_p": m.dop.p, "dop_h": m.dop.h,
                       "dop_v": m.dop.v, "dop_t": m.dop.t}
                write(kind, row); gps_quality[kind][str(m.fix)] += 1
            elif kind == "ins":
                ns = stamp_ns(m.header)
                row = {"header_ns": ns, "frame_id": m.header.frame_id,
                       "mode": m.insstatus.mode, "gps_fix": m.insstatus.gps_fix,
                       "position_uncertainty_m": m.posu, "velocity_uncertainty_mps": m.velu,
                       "lat": m.poslla.x, "lon": m.poslla.y, "alt": m.poslla.z}
                write(kind, row); gps_quality["ins_mode"][str(m.insstatus.mode)] += 1
            elif kind == "clock":
                ns = int(m.clock.sec) * 1_000_000_000 + int(m.clock.nanosec)
                write(kind, {"clock_ns": ns})
            elif kind == "kistler":
                ns = stamp_ns(m.header)
                row = {"header_ns": ns, "vx": m.velocity.x, "vy": m.velocity.y,
                       "vz": m.velocity.z, "resultant_vx": m.resultant_velocity.x,
                       "resultant_vy": m.resultant_velocity.y, "resultant_vz": m.resultant_velocity.z,
                       "raw_vx": m.velocity_raw.x, "raw_vy": m.velocity_raw.y,
                       "raw_vz": m.velocity_raw.z, "raw_resultant_vx": m.resultant_velocity_raw.x,
                       "raw_resultant_vy": m.resultant_velocity_raw.y,
                       "raw_resultant_vz": m.resultant_velocity_raw.z,
                       "angle": m.angle, "distance": m.distance, "path_radius": m.path_radius}
                write(kind, row)
            elif kind == "kistler_status":
                ns = stamp_ns(m.header)
                row = {"header_ns": ns, "sensor_id": m.sensor_id, "stst": m.stst,
                       "head_status": m.head_status, "direction_head_is_valid": m.direction_head_is_valid,
                       "direction_head": m.direction_head, "temperature_ok": m.temperature_ok}
                write(kind, row)
            elif kind == "wheel":
                ns = stamp_ns(m.header)
                write(kind, {"header_ns": ns, "fl_rad_s": m.fl_rad_s, "fr_rad_s": m.fr_rad_s,
                             "rl_rad_s": m.rl_rad_s, "rr_rad_s": m.rr_rad_s})
            else:
                header = getattr(m, "header", None)
                ns = stamp_ns(header) if header is not None else int(recv_ns)
                write(kind, {"header_ns": ns, "message_json": json.dumps(str(m))})
            b = stamp_bounds.setdefault(kind, [ns, ns]); b[0] = min(b[0], ns); b[1] = max(b[1], ns)
    finally:
        for f in files.values(): f.close()

    match_ids = Counter(int(r["observation_id"]) for r in matches)
    diag_rows = []
    for r in lidar_diags:
        try: v = json.loads(r["values_json"])
        except json.JSONDecodeError: v = {}
        diag_rows.append((r, v))
    diag_ids = Counter(int(v["observation_id"]) for _, v in diag_rows if v.get("observation_id", "").isdigit())
    reasons = Counter(r["message"] for r, _ in diag_rows)
    levels = Counter(str(r["level"]) for r, _ in diag_rows)
    quality = Counter(v.get("quality", "missing") for _, v in diag_rows)
    diag_by_id = {}
    for r, v in diag_rows:
        if v.get("observation_id", "").isdigit(): diag_by_id.setdefault(int(v["observation_id"]), []).append(v)
    pair = []
    for m in matches:
        ds = diag_by_id.get(int(m["observation_id"]), [])
        exact = [d for d in ds if int(d.get("header_ns", "-1")) == int(m["header_ns"])]
        pair.append({"observation_id": m["observation_id"], "header_ns": m["header_ns"],
                     "diag_count": len(ds), "header_exact_diag_count": len(exact),
                     "backend": m["backend"], "matcher_valid": m["matcher_valid"],
                     "converged": m["converged"],
                     "fusion_state": exact[-1].get("fusion_state", "missing") if exact else "missing",
                     "decision": exact[-1].get("acceptance_reason", exact[-1].get("quality_reason", "missing")) if exact else "missing"})
    with (out / "match_lifecycle.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(pair[0]) if pair else ["observation_id"]); w.writeheader(); w.writerows(pair)

    odom.sort()
    dts = [(b[0]-a[0])*1e-9 for a, b in zip(odom, odom[1:]) if b[0] > a[0]]
    distances, speeds = [], []
    for a, b in zip(odom, odom[1:]): distances.append(math.hypot(b[1]-a[1], b[2]-a[2]))
    for _, _, _, vx, vy in odom: speeds.append(math.hypot(vx, vy))
    def pct(vals, p):
        if not vals: return None
        vals = sorted(vals); return vals[min(len(vals)-1, round((len(vals)-1)*p/100))]
    exact_pairs = sum(1 for p in pair if p["header_exact_diag_count"] == 1)
    summary = {
        "bag": str(bag_dir), "topic_counts": dict(counts), "stamp_bounds_ns": stamp_bounds,
        "lidar_matches": {"count": len(matches), "unique_ids": len(match_ids),
            "duplicate_id_count": sum(n-1 for n in match_ids.values() if n > 1),
            "backend_counts": dict(Counter(r["backend"] for r in matches)),
            "matcher_valid_true": sum(bool(r["matcher_valid"]) for r in matches),
            "converged_true": sum(bool(r["converged"]) for r in matches)},
        "lidar_diagnostics": {"count": len(lidar_diags), "unique_observation_ids": len(diag_ids),
            "duplicate_id_count": sum(n-1 for n in diag_ids.values() if n > 1),
            "exactly_one_header_matched_diagnostic": exact_pairs,
            "missing_or_nonunique_match_diagnostics": len(matches)-exact_pairs,
            "levels": dict(levels), "qualities": dict(quality), "reasons": dict(reasons)},
        "formal_odom": {"count": len(odom), "frequency_hz_median": 1/pct(dts, 50) if dts and pct(dts,50)>0 else None,
            "interval_ms_p50": 1000*pct(dts,50), "interval_ms_p99": 1000*pct(dts,99),
            "path_length_m": sum(distances), "speed_mps_p50": pct(speeds,50),
            "speed_mps_p95": pct(speeds,95), "speed_mps_p99": pct(speeds,99), "speed_mps_max": max(speeds) if speeds else None},
        "gnss_raw_quality_counts": {k: dict(v) for k, v in gps_quality.items()},
        "gnss_quality_note": "Raw VectorNav fix values are reported literally; enum value 8 is not assigned RTK semantics by this script.",
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
