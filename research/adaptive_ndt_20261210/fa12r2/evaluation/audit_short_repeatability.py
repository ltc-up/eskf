#!/usr/bin/env python3
"""Summarize repeated SIM-1 closed-loop qualification without hiding failures."""
from __future__ import annotations

import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path


def rows(path: Path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def audit(root: Path) -> dict:
    traces = [rows(root / f"run_{i:02d}" / "state_trace.csv") for i in range(1, 4)]
    events = [rows(root / f"run_{i:02d}" / "event_trace.csv") for i in range(1, 4)]
    state_cols = ["px", "py", "pz", "vx", "vy", "vz", "qx", "qy", "qz", "qw"]
    ref = traces[0]
    pairwise = []
    for run_index in (1, 2):
        cur = traces[run_index]
        max_abs, location = 0.0, None
        group_max = collections.defaultdict(float)
        first_numeric = None
        for row_index, (a, b) in enumerate(zip(ref, cur)):
            for col in state_cols:
                delta = abs(float(a[col]) - float(b[col]))
                if delta > max_abs:
                    max_abs, location = delta, {"row": row_index, "header_ns": a["state_header_ns"], "column": col}
                if delta > 1e-6 and first_numeric is None:
                    first_numeric = {"row": row_index, "header_ns": a["state_header_ns"], "column": col, "delta": delta}
                grp = "position" if col in {"px", "py", "pz"} else "velocity" if col in {"vx", "vy", "vz"} else "attitude_components"
                group_max[grp] = max(group_max[grp], delta)
            delta_id = abs(int(a["event_cutoff_id"]) - int(b["event_cutoff_id"]))
            group_max["event_cutoff_id"] = max(group_max["event_cutoff_id"], float(delta_id))
        pairwise.append({"reference_run": 1, "run": run_index + 1, "rows": [len(ref), len(cur)],
                         "max_state_component_delta": max_abs, "max_delta_location": location,
                         "first_numeric_divergence": first_numeric, "group_max": dict(group_max)})

    event_info = []
    for index, run in enumerate(events):
        identity = [(x["source"], x["event_stamp_ns"], x.get("observation_id", "")) for x in run]
        counter = collections.Counter(identity)
        seq_diff = None
        if index:
            ref_seq = [(x["source"], x["event_stamp_ns"], x.get("observation_id", "")) for x in events[0]]
            seq_diff = next((i for i, pair in enumerate(zip(ref_seq, identity)) if pair[0] != pair[1]), None)
        event_info.append({"run": index + 1, "event_count": len(run),
                           "counts_by_source": dict(collections.Counter(x["source"] for x in run)),
                           "identity_sha256": hashlib.sha256(json.dumps(identity, separators=(",", ":")).encode()).hexdigest(),
                           "first_sequence_difference_vs_run1": seq_diff,
                           "identity_multiset_equal_run1": counter == collections.Counter(
                               (x["source"], x["event_stamp_ns"], x.get("observation_id", "")) for x in events[0])})
    lidar_maps = [{x["observation_id"]: x for x in run if x["source"] == "LIDAR"} for run in events]
    lidar_comparison = []
    for index in (1, 2):
        a, b = lidar_maps[0], lidar_maps[index]
        common = sorted(a.keys() & b.keys())
        diff_values, position_deltas, yaw_deltas = [], [], []
        for key in common:
            position_delta = sum((float(a[key][f"m{i}"]) - float(b[key][f"m{i}"])) ** 2 for i in range(3)) ** 0.5
            yaw_delta = abs((float(a[key]["m3"]) - float(b[key]["m3"]) + 3.141592653589793) %
                            (2.0 * 3.141592653589793) - 3.141592653589793)
            position_deltas.append((position_delta, key, a[key]["event_stamp_ns"]))
            yaw_deltas.append((yaw_delta, key, a[key]["event_stamp_ns"]))
            if position_delta > 1e-6 or yaw_delta > 1e-6:
                diff_values.append(key)
        lidar_comparison.append({"run": index + 1, "counts": [len(a), len(b)],
                                 "common_observations": len(common),
                                 "missing_from_run": sorted(a.keys() - b.keys()),
                                 "extra_in_run": sorted(b.keys() - a.keys()),
                                 "pose_changed_gt_1e-6_count": len(diff_values),
                                 "max_translation_delta_m": {"value": max(position_deltas)[0], "observation_id": max(position_deltas)[1], "stamp_ns": max(position_deltas)[2]} if position_deltas else None,
                                 "max_yaw_delta_rad": {"value": max(yaw_deltas)[0], "observation_id": max(yaw_deltas)[1], "stamp_ns": max(yaw_deltas)[2]} if yaw_deltas else None})
    results = [json.loads((root / f"run_{i:02d}" / "result.json").read_text()) for i in range(1, 4)]
    qualification = json.loads((root / "qualification.json").read_text())
    return {
        "classification": "ENGINEERING_INVALID_FOR_MAP_COMPARISON" if not qualification.get("repeatable") else "VALID_REPEATABLE",
        "qualification_status": qualification.get("status"),
        "qualification_reason": qualification.get("reason"),
        "init_headers_ns": [r["init"]["header_ns"] for r in results],
        "init_payload_sha256": [r["init"]["payload_sha256"] for r in results],
        "native_initialization": [r.get("native_initialized") for r in results],
        "native_activation": [r.get("native_activation", {}).get("publication_active") for r in results],
        "native_final_state": [r.get("final_native_state") for r in results],
        "complete_playback": [r.get("status") == "PASS" and r.get("final_native_state") == "TRACKING" for r in results],
        "final_vector_max_delta": qualification.get("max_final_result_delta"),
        "state_trajectory": qualification.get("trajectory_repeatability"),
        "state_pairwise": pairwise,
        "event_orders": event_info,
        "lidar_match_comparison": lidar_comparison,
        "result_files": [{"run": i, "sha256": sha(root / f"run_{i:02d}/state_trace.csv"), "rows": len(traces[i-1])} for i in (1, 2, 3)],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_root", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    result = audit(args.run_root)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
