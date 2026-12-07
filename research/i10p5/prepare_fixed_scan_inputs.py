#!/usr/bin/env python3
"""Decode selected P5 PointCloud2 CDR snapshots to lossless binary PCD."""
import argparse
import csv
from pathlib import Path

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture-index", required=True, type=Path)
    ap.add_argument("--frames", nargs="+", type=int, required=True)
    ap.add_argument("--ndt-pose-csv", required=True, type=Path,
                    help="P5 extracted /localization/ndt_pose.csv, joined by exact Header")
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    wanted = set(args.frames)
    found = {}
    with args.capture_index.open(newline="") as f:
        for r in csv.DictReader(f):
            fid = int(r["physical_frame_id"])
            if fid in wanted:
                found.setdefault(fid, r)
    missing = wanted - found.keys()
    if missing:
        raise SystemExit(f"physical frames missing from capture index: {sorted(missing)}")
    poses={}
    with args.ndt_pose_csv.open(newline="") as f:
        for p in csv.DictReader(f):
            poses[p["header_ns"]]=p
    fields_out = ["physical_frame_id", "header_ns", "seed_header_ns", "seed_x", "seed_y", "seed_z",
                  "seed_qx", "seed_qy", "seed_qz", "seed_qw", "matched_x", "matched_y", "matched_z",
                  "matched_qx", "matched_qy", "matched_qz", "matched_qw", "valid", "converged",
                  "translation_correction_m", "rotation_correction_rad", "map_version", "map_header_ns",
                  "map_points", "map_hash_fnv64", "map_center_x", "map_center_y", "map_center_z",
                  "active_shape", "active_min_x", "active_min_y", "active_min_z", "active_max_x",
                  "active_max_y", "active_max_z", "active_radius", "scan_pcd", "target_pcd"]
    with (args.out/"inputs.csv").open("w", newline="") as outf:
        writer=csv.DictWriter(outf, fieldnames=fields_out); writer.writeheader()
        for fid in sorted(wanted):
            r=found[fid]
            pose=poses.get(r["header_ns"])
            if pose is None:
                raise RuntimeError(f"no exact-header NDT pose for frame {fid}")
            cloud=deserialize_message(Path(r["scan_file"]).read_bytes(), PointCloud2)
            if cloud.point_step != 16 or cloud.width*cloud.height <= 0 or cloud.is_bigendian:
                raise RuntimeError(f"unexpected PointCloud2 layout at frame {fid}")
            offsets={f.name:f.offset for f in cloud.fields}
            if offsets != {"x":0,"y":4,"z":8,"intensity":12}:
                raise RuntimeError(f"unexpected fields at frame {fid}: {offsets}")
            scan=args.out/f"scan_{fid}.pcd"
            n=cloud.width*cloud.height
            header=("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
                    "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
                    f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
            with scan.open("wb") as sf:
                sf.write(header.encode("ascii")); sf.write(bytes(cloud.data))
            target=Path(r["map_file"])
            row={k:r[k] for k in fields_out if k in r}
            row.update(matched_x=pose["x"], matched_y=pose["y"], matched_z=pose["z"],
                       matched_qx=pose["qx"], matched_qy=pose["qy"], matched_qz=pose["qz"],
                       matched_qw=pose["qw"])
            row.update(scan_pcd=str(scan), target_pcd=str(target))
            writer.writerow(row)
            print(f"frame={fid} header={cloud.header.stamp.sec}.{cloud.header.stamp.nanosec:09d} "
                  f"source_points={n} target={r['map_points']} roi={target}")
    (args.out/"source_note.txt").write_text(
        "PointCloud2 was deserialized from exact P5 CDR and its 16-byte x/y/z/intensity records were "
        "copied losslessly into binary PCD. Target PCD paths reference the exact per-frame ROI snapshot; "
        "Seed and ROI metadata are copied from capture_index.csv.\n")


if __name__ == "__main__":
    main()
