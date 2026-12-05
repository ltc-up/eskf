#!/usr/bin/env python3
"""Generate the three frozen I10-P2 frontend YAMLs from the P1 defaults."""
from copy import deepcopy
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "config"
BASE = yaml.safe_load((ROOT / "experimental/lidar_ros/config/lidar_ndt_param.yaml").read_text())
G1 = yaml.safe_load((ROOT / "experimental/lidar/config/g1_omp_4threads.yaml").read_text())
G2 = yaml.safe_load((ROOT / "experimental/lidar/config/g2_far_cuda.yaml").read_text())

def make(name, backend, profile=None):
    cfg = deepcopy(BASE)
    cfg["pcd_path"] = "/home/ltc/flyagle/data/map_data/map_1224.pcd"
    cfg["ekf_topic_name"] = "/localization/eskf/seed_odom"
    cfg["registration_backend"] = backend
    cfg["use_gpu_ndt"] = backend == "ndt_cuda"
    cfg["rviz_debug"] = False
    cfg["enable_profiling"] = True
    if profile:
        for key, value in profile.items():
            if key not in ("registration_backend", "publish_atomic_match"):
                cfg[key] = value
    (OUT / name).write_text(yaml.safe_dump(cfg, sort_keys=False))

make("G0_cuda_ndt.yaml", "ndt_cuda")
make("G1_small_gicp_omp4.yaml", "small_gicp", G1)
make("G2_far_cuda_gicp.yaml", "far_cuda_gicp", G2)
