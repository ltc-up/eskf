#!/usr/bin/env python3
"""Run one synchronized native K0/shadow local outage test from SIM-0 init."""
import argparse
import importlib.util
import os
from pathlib import Path

PHASE_ROOT = Path("/media/ltc/新加卷/autoeagle/phase_nm8b_short_prediction_2026-12-12")
RUNNER = Path(__file__).resolve().parents[1] / "e1_capture.py"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", type=int, choices=range(4), required=True)
    ap.add_argument("--window", type=float, required=True, help="seconds from raw SIM-0 first GT Header")
    ap.add_argument("--outage", type=float, default=5.0)
    ap.add_argument("--recovery", type=float, default=15.0)
    ap.add_argument("--tag", required=True)
    args = ap.parse_args()
    spec = importlib.util.spec_from_file_location("e1_capture", RUNNER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    run_root = PHASE_ROOT / "runs" / f"eskf_ndt_omp_{args.tag}"
    if run_root.exists():
        raise RuntimeError(f"refusing to overwrite {run_root}")
    module.OUT = PHASE_ROOT / "runs"
    module.WINDOWS_OFFSETS = [(args.window, args.window + args.outage + args.recovery)]

    # The capture runner calls safe_dump once for the NDT config and once for
    # the ESKF config. Add only opt-in NM8B research parameters to the latter.
    original_dump = module.yaml.safe_dump
    raw_gt_start_s = module.gt_start_pose()[3]
    start_ns = round((raw_gt_start_s + args.window) * 1e9)
    end_ns = start_ns + round(args.outage * 1e9)
    original_main = module.main

    def safe_dump(data, *dump_args, **dump_kwargs):
        if isinstance(data, dict) and "/**" in data:
            pars = data["/**"].get("ros__parameters", {})
            if "use_lidar_pose" in pars:
                pars["research.native_shadow_path"] = str(run_root / "shadow_states.csv")
                pars["research.native_shadow_kistler_gain_mode"] = args.mode
                pars["research.native_shadow_trace_period_ns"] = 100_000_000
                pars["research.nm8b_gain_start_ns"] = start_ns
                pars["research.nm8b_gain_end_ns"] = end_ns
                pars["research.nm8b_lidar_drop_start_ns"] = start_ns
                pars["research.nm8b_lidar_drop_end_ns"] = end_ns
                pars["research.nm8b_window_id"] = args.tag
                pars["research.state_trace_path"] = str(run_root / "primary_states.csv")
                pars["research.event_trace_path"] = str(run_root / "primary_events.csv")
        return original_dump(data, *dump_args, **dump_kwargs)

    module.yaml.safe_dump = safe_dump
    module.WINDOWS_OFFSETS = [(args.window, args.window + args.outage + args.recovery)]
    # e1_capture's --duration is bag-origin-relative; include the full replay
    # prefix, the Header-defined outage, and a post-recovery suffix.
    duration = args.window + args.outage + args.recovery + 7.0
    os.environ["NM8B_WINDOW_START_NS"] = str(start_ns)
    import sys
    sys.argv = [str(RUNNER), "eskf", "--duration", str(duration), "--rate", "1", "--tag", args.tag]
    original_main()


if __name__ == "__main__":
    main()
