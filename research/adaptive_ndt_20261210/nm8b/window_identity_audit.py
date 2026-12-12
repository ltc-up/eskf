#!/usr/bin/env python3
"""Verify NM7 offsets against raw GT origin and quantify NM8's label shift."""
import argparse
import csv
import json
from pathlib import Path

WINDOWS = (49.1, 85.8, 118.6, 145.3, 197.7)
GT_NAME = "sim0_ground_truth_map_base.csv"


def rows(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nm8", type=Path, required=True)
    ap.add_argument("--nm7", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    gt = rows(a.nm8 / GT_NAME)
    gt_origin = int(gt[0]["header_ns"])
    init_rows = rows(a.nm8 / "k1_shadow_states.csv")
    init = next(r for r in init_rows if r.get("source") == "INITIALIZE")
    init_ns = int(init["state_stamp_n0"])
    nm7_identity = {}
    for offset in WINDOWS:
        p = a.nm7 / f"arrival_{offset:.1f}.csv"
        if not p.exists():
            nm7_identity[str(offset)] = {"status": "MISSING_ARCHIVE", "path": str(p)}
            continue
        data = rows(p)
        first = data[0]
        stamp_col = next((k for k in ("state_stamp_ns", "stamp_ns", "header_ns") if k in first), None)
        if stamp_col is None:
            nm7_identity[str(offset)] = {"status": "UNIDENTIFIABLE_SCHEMA", "fields": list(first)}
            continue
        stamp = int(first[stamp_col])
        nm7_identity[str(offset)] = {"status": "MEASURED", "first_state_ns": stamp,
                                     "seconds_from_gt_origin": (stamp - gt_origin) / 1e9,
                                     "seconds_from_init": (stamp - init_ns) / 1e9}
    out = {"raw_gt_origin_ns": gt_origin, "initialization_state_header_ns": init_ns,
           "init_minus_gt_origin_s": (init_ns - gt_origin) / 1e9,
           "nm8_previous_window_reference": "initialization state Header + named offset",
           "nm7_physical_window_reference": "raw SIM-0 first GT Header + named offset",
           "fixed_shift_s": (init_ns - gt_origin) / 1e9,
           "nm7_archived_window_identity": nm7_identity,
           "historical_note": "The shift is a time-origin label error; old ablations remain whole-run arms and sparse-checkpoint context, not strict local-window same-initial-state tests."}
    a.out.write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
