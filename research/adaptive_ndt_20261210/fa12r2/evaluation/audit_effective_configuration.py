#!/usr/bin/env python3
"""Audit the effective SIM-1 configuration and sourced ROS overlays pre-run."""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import subprocess
from pathlib import Path

import yaml


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def audit(config_path: Path, repo: Path, phase: Path, expected_map: Path) -> dict:
    cfg = yaml.safe_load(config_path.read_text())
    physical = repo / "research/sim1"
    fusion = yaml.safe_load((physical / "lidar_fusion_sim.yaml").read_text())
    ndt = yaml.safe_load((physical / "ndt_sim.yaml").read_text())
    eskf = yaml.safe_load((physical / "eskf_sim.yaml").read_text())
    generated_eskf = yaml.safe_load(Path(cfg["parameter_file"]).read_text())
    source_cmd = cfg["stack_command"][-1]
    expected_eskf = copy.deepcopy(eskf["/**"]["ros__parameters"])
    aliases = {"/flyeagle/vectornav/raw/imu": "/vectornav/raw/imu",
               "/flyeagle/vectornav/raw/common": "/vectornav/raw/common",
               "/flyeagle/vectornav/raw/attitude": "/vectornav/raw/attitude",
               "/flyeagle/vectornav/raw/gps": "/vectornav/raw/gps",
               "/flyeagle/vectornav/raw/gps2": "/vectornav/raw/gps2"}
    expected_eskf["topics"] = {k: aliases.get(v, v) for k, v in expected_eskf["topics"].items()}
    expected_eskf["lidar"]["atomic_input"] = False
    expected_eskf["research"] = {"export_lidar_matrices": True, "event_trace_path": "event_trace.csv",
                                  "state_trace_path": "state_trace.csv", "seed_trace_path": "seed_trace.csv"}
    checks = {
        "sim_bag_path": str(cfg["bag_path"]).endswith("/closed_loop_input"),
        "instantaneous_sim_fusion": fusion.get("use_undistortion") is False and fusion.get("undistort_to_frame_end") is False,
        "sim_lidar_extrinsics": fusion.get("lidar_external") == [[2.123, 0, 0.976, 180, -90, 0],
            [1.56, 0.13, 1.03, -60, -90, 0], [1.56, -0.13, 1.03, 60, -90, 0]],
        "native_ndt_parameters": ndt.get("resolution") == 1.5 and ndt.get("leaf_size") == 0.8 and ndt.get("registration_backend") == "ndt_omp",
        "simulator_map_identity": Path(ndt["pcd_path"]).resolve() == expected_map.resolve(),
        "native_pose_interface": generated_eskf["/**"]["ros__parameters"]["topics"]["lidar_pose"] == "/localization/ndt_pose" and
            generated_eskf["/**"]["ros__parameters"]["lidar"]["atomic_input"] is False,
        "only_documented_sim_topic_and_trace_changes": generated_eskf["/**"]["ros__parameters"] == expected_eskf,
        "source_uses_research_eskf_overlay": f"source {phase}/install/eskf_overlay/setup.bash" in source_cmd and
            f"test \"$(ros2 pkg prefix eskf_localizer)\" = \"{phase}/install/eskf_overlay/eskf_localizer\"" in source_cmd,
        "no_real_car_fusion_runtime": "lidar_fusion_undistorition_v1" not in source_cmd,
        "simulated_clock": "use_sim_time" in (repo / "research/adaptive_ndt_20261210/fa12r2/support/sim1_closed_loop.launch.py").read_text(),
        "qos_profile_sim1": Path(cfg["qos_override_file"]).name == "sim1_qos_overrides.yaml",
        "declared_short_window": int(cfg["pre_init_warmup_ns"]) > 0 and int(cfg["event_window_after_init_ns"]) > 0,
    }
    source_only = source_cmd.split(" && export OMP_NUM_THREADS", 1)[0]
    probe = source_only + " && printf '\\n' && ros2 pkg prefix lidar_fusion_undistorition && ros2 pkg prefix lidar_ndt && ros2 pkg prefix eskf_localizer"
    resolved = subprocess.run(["bash", "-lc", probe], capture_output=True, text=True, timeout=30)
    prefixes = resolved.stdout.strip().splitlines()[-3:] if resolved.returncode == 0 else []
    checks["resolved_sim_fusion_prefix"] = bool(prefixes and prefixes[0] == "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/lidar_fusion_undistorition")
    checks["resolved_ndt_overlay_prefix"] = bool(prefixes and prefixes[1] == f"{phase}/install/ndt_overlay/lidar_ndt")
    checks["resolved_eskf_overlay_prefix"] = bool(prefixes and prefixes[2] == f"{phase}/install/eskf_overlay/eskf_localizer")
    file_hashes = {str(p): digest(p) for p in (physical / "lidar_fusion_sim.yaml", physical / "ndt_sim.yaml",
        physical / "eskf_sim.yaml", config_path, Path(cfg["parameter_file"]), Path(cfg["qos_override_file"]), expected_map)}
    return {"status": "PASS" if all(checks.values()) else "FAIL", "checks": checks,
            "resolved_package_prefixes": prefixes, "resolved_prefix_probe_returncode": resolved.returncode,
            "resolved_prefix_probe_stderr": resolved.stderr[-2000:], "sha256": file_hashes,
            "bag_path": cfg["bag_path"], "map_path": str(expected_map),
            "window": {"warmup_ns": cfg["pre_init_warmup_ns"], "post_init_ns": cfg["event_window_after_init_ns"],
                       "record_start_ns": cfg["record_window_start_ns"], "record_end_ns": cfg["record_window_end_ns"]}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("config", type=Path)
    ap.add_argument("--repo", type=Path, required=True)
    ap.add_argument("--phase", type=Path, required=True)
    ap.add_argument("--map", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    result = audit(args.config, args.repo, args.phase, args.map)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    if result["status"] != "PASS":
        raise SystemExit(2)


if __name__ == "__main__":
    main()
