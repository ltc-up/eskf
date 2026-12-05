#!/usr/bin/env python3
"""Merge an explicit frontend overlay without editing the original runtime YAML."""
import argparse
from pathlib import Path
import yaml
p = argparse.ArgumentParser()
p.add_argument("--base", type=Path, required=True)
p.add_argument("--overlay", type=Path, required=True)
p.add_argument("--output", type=Path, required=True)
a = p.parse_args()
if a.output.exists():
    p.error("refuse to overwrite existing configuration")
def merge(base, patch):
    for key, value in patch.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base
base = yaml.safe_load(a.base.read_text())
config = merge(base, yaml.safe_load(a.overlay.read_text()))
if config.get("registration_backend") not in ("ndt_cuda", "ndt_omp", "small_gicp", "far_cuda_gicp"):
    p.error("unknown registration_backend")
a.output.parent.mkdir(parents=True, exist_ok=True)
a.output.write_text(yaml.safe_dump(config, sort_keys=False))
