#!/usr/bin/env python3
"""Decode captured sensor_msgs/PointCloud2 CDR to binary XYZ-intensity PCD."""
import argparse
import csv
import hashlib
import json
import struct
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture_root", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--max-frames", type=int, default=0)
    args = ap.parse_args()
    index = args.capture_root / "capture" / "capture_index_precise.csv"
    rows = list(csv.DictReader(index.open(newline="")))
    if args.max_frames > 0:
        rows = rows[:args.max_frames]
    args.out.mkdir(parents=True, exist_ok=True)
    manifest = []
    for row in rows:
        cdr = Path(row["scan_file"])
        buf = cdr.read_bytes()
        msg = deserialize_message(buf, PointCloud2)
        field_names = {f.name for f in msg.fields}
        if not {"x", "y", "z"}.issubset(field_names):
            raise RuntimeError(f"missing xyz fields: {cdr}")
        intensity_name = "intensity" if "intensity" in field_names else None
        names = ["x", "y", "z"] + ([intensity_name] if intensity_name else [])
        points = point_cloud2.read_points(msg, field_names=names, skip_nans=True)
        raw = bytearray()
        count = 0
        for item in points:
            vals = [float(item[k]) for k in names]
            if intensity_name is None:
                vals.append(0.0)
            raw.extend(struct.pack("<ffff", *vals))
            count += 1
        if count == 0:
            raise RuntimeError(f"empty decoded point cloud: {cdr}")
        out_pcd = args.out / f"fused_{row['physical_frame_id']}.pcd"
        header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION .7\n"
                  "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
                  f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                  f"POINTS {count}\nDATA binary\n").encode()
        out_pcd.write_bytes(header + raw)
        manifest.append({"physical_frame_id": row["physical_frame_id"],
                         "header_ns": row["header_ns"], "source_file": row["source_file"],
                         "map_file": row["map_file"], "scan_cdr": str(cdr),
                         "fused_pcd": str(out_pcd), "fused_points": count,
                         "fused_points_sha256": hashlib.sha256(raw).hexdigest(),
                         "scan_cdr_sha256": hashlib.sha256(buf).hexdigest(),
                         "source_points": row["source_points"],
                         "source_hash_fnv64": row["source_hash_fnv64"],
                         "seed_header_ns": row["seed_header_ns"],
                         "seed": [row[f"seed_{k}"] for k in ("x", "y", "z", "qx", "qy", "qz", "qw")],
                         "match": [row[f"match_{k}"] for k in ("x", "y", "z", "qx", "qy", "qz", "qw")],
                         "valid": row["valid"], "converged": row["converged"]})
    (args.out / "decoded_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    csv_fields = ["event_id", "physical_frame_id", "header_ns", "seed_x", "seed_y", "seed_z",
                  "seed_qx", "seed_qy", "seed_qz", "seed_qw", "source_hash_fnv64",
                  "source_file", "map_file", "fused_pcd", "fused_points", "source_points", "fused_points_sha256",
                  "scan_cdr_sha256", "source_sha256", "map_sha256"]
    with (args.out / "source_independent_manifest.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=csv_fields)
        writer.writeheader()
        for row in manifest:
            src = Path(row["source_file"]); mp = Path(row["map_file"])
            writer.writerow({"event_id": row["physical_frame_id"],
                             "physical_frame_id": row["physical_frame_id"],
                             "header_ns": row["header_ns"],
                             **dict(zip(("seed_x", "seed_y", "seed_z", "seed_qx", "seed_qy", "seed_qz", "seed_qw"), row["seed"])),
                             "source_hash_fnv64": row["source_hash_fnv64"],
                             "source_file": row["source_file"], "map_file": row["map_file"],
                             "fused_pcd": row["fused_pcd"], "fused_points": row["fused_points"],
                             "source_points": row["source_points"],
                             "fused_points_sha256": row["fused_points_sha256"],
                             "scan_cdr_sha256": row["scan_cdr_sha256"],
                             "source_sha256": hashlib.sha256(src.read_bytes()).hexdigest(),
                             "map_sha256": hashlib.sha256(mp.read_bytes()).hexdigest()})
    print(json.dumps({"frames": len(manifest), "points": sum(r["fused_points"] for r in manifest),
                      "out": str(args.out)}, indent=2))


if __name__ == "__main__":
    main()
