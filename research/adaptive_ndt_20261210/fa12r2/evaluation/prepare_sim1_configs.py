#!/usr/bin/env python3
"""Generate topic-alias-only configs from the pinned SIM-1 physical configs."""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[3] / "sim1"
SIM_FUSION = ROOT / "lidar_fusion_sim.yaml"
SIM_NDT = ROOT / "ndt_sim.yaml"
SIM_ESKF = ROOT / "eskf_sim.yaml"
EXPECTED_LIDAR = [[2.123, 0, 0.976, 180, -90, 0],
                  [1.56, 0.13, 1.03, -60, -90, 0],
                  [1.56, -0.13, 1.03, 60, -90, 0]]


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def load(path: Path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def generate(out: Path, map_path: Path) -> dict:
    out.mkdir(parents=True, exist_ok=False)
    fusion = load(SIM_FUSION)
    ndt = load(SIM_NDT)
    eskf = load(SIM_ESKF)
    if fusion["use_undistortion"] is not False or fusion["undistort_to_frame_end"] is not False:
        raise RuntimeError("SIM-1 must be instantaneous and must preserve source Header")
    if fusion["lidar_external"] != EXPECTED_LIDAR:
        raise RuntimeError("SIM-1 recorded-TF LiDAR extrinsics changed")
    if ndt["registration_backend"] != "ndt_omp" or ndt["resolution"] != 1.5 or ndt["leaf_size"] != 0.8:
        raise RuntimeError("SIM-1 native NDT settings changed")
    if not map_path.is_file():
        raise FileNotFoundError(map_path)
    ndt["pcd_path"] = str(map_path)
    # The normalized simulator bag aliases VectorNav topics without changing payloads.
    ndt["common_topic_name"] = "/vectornav/raw/common"
    p = eskf["/**"]["ros__parameters"]
    aliases = {"/flyeagle/vectornav/raw/imu": "/vectornav/raw/imu",
               "/flyeagle/vectornav/raw/common": "/vectornav/raw/common",
               "/flyeagle/vectornav/raw/attitude": "/vectornav/raw/attitude",
               "/flyeagle/vectornav/raw/gps": "/vectornav/raw/gps",
               "/flyeagle/vectornav/raw/gps2": "/vectornav/raw/gps2"}
    for key, value in list(p["topics"].items()):
        p["topics"][key] = aliases.get(value, value)
    # The pinned SIM-1 NDT publishes PoseWithCovarianceStamped, not the newer
    # research LidarMatch atomic message. Use the existing pose input path.
    if p["topics"]["lidar_pose"] != "/localization/ndt_pose":
        raise RuntimeError("SIM-1 native NDT pose topic changed")
    p["lidar"]["atomic_input"] = False
    p.setdefault("research", {})
    p["research"]["export_lidar_matrices"] = True
    p["research"]["event_trace_path"] = "event_trace.csv"
    p["research"]["state_trace_path"] = "state_trace.csv"
    p["research"]["seed_trace_path"] = "seed_trace.csv"
    (out / "fusion_sim1.yaml").write_text(yaml.safe_dump(fusion, sort_keys=False))
    (out / "ndt.yaml").write_text(yaml.safe_dump(ndt, sort_keys=False))
    (out / "eskf.yaml").write_text(yaml.safe_dump(eskf, sort_keys=False))
    return {"physical_sources": {str(f): sha(f) for f in (SIM_FUSION, SIM_NDT, SIM_ESKF)},
            "generated": {name: sha(out / name) for name in ("fusion_sim1.yaml", "ndt.yaml", "eskf.yaml")},
            "map_path": str(map_path), "map_sha256": sha(map_path),
            "sim1_instantaneous_cloud": True, "use_undistortion": False,
            "undistort_to_frame_end": False, "lidar_external": fusion["lidar_external"],
            "ndt_resolution_m": ndt["resolution"], "source_leaf_m": ndt["leaf_size"],
            "topic_aliases_only": True,
            "lidar_transport": "geometry_msgs/msg/PoseWithCovarianceStamped",
            "lidar_input_topic": "/localization/ndt_pose",
            "atomic_lidar_match_input": False}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--map", type=Path, required=True)
    args = ap.parse_args()
    result = generate(args.output, args.map)
    (args.output / "config_manifest.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))

if __name__ == "__main__":
    main()
