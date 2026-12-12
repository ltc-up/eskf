#!/usr/bin/env python3
"""Combine NM8-B horizon and event-mask summaries from immutable run outputs."""
import argparse
import csv
import json
from pathlib import Path


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    root = args.root
    rows = []
    for mode, tag in ((0, "dev85_k0_serial"), (1, "dev85_k1"),
                      (2, "dev85_k2"), (3, "dev85_k3_retry2")):
        path = root / f"motion_horizons_k{mode}_dev85.csv"
        if not path.exists():
            continue
        for row in read_csv(path):
            row["mode"] = mode
            row["run_tag"] = tag
            rows.append(row)
    if rows:
        fields = ["mode", "run_tag"] + [k for k in rows[0] if k not in ("mode", "run_tag")]
        with (args.out / "motion_horizons.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader(); w.writerows(rows)
    decomp = []
    for mode, tag in ((0, "dev85_k0_serial"), (1, "dev85_k1"),
                      (2, "dev85_k2"), (3, "dev85_k3_retry2")):
        p = root / f"gain_{tag}.json"
        if not p.exists():
            continue
        s = json.loads(p.read_text())
        decomp.append({"mode": mode, "run_tag": tag,
                       "events": s["unique_events_in_window"],
                       "mask_matches": s["active_mask_matches"],
                       "all_masks_match": s["all_events_mask_matches"],
                       "attitude_delta_median_rad": s["active_raw_attitude_delta_rad"]["median"],
                       "attitude_delta_p95_rad": s["active_raw_attitude_delta_rad"]["p95"],
                       "bg_delta_median_rad_s": s["active_raw_bg_delta_rad_s"]["median"],
                       "bg_delta_p95_rad_s": s["active_raw_bg_delta_rad_s"]["p95"],
                       "applied_attitude_delta_median_rad": s["active_applied_attitude_delta_rad"]["median"],
                       "applied_bg_delta_median_rad_s": s["active_applied_bg_delta_rad_s"]["median"],
                       "held_imu_offset_status": "UNAVAILABLE_EVENT_EXPORT_ZERO"})
    if decomp:
        with (args.out / "gain_effect_decomposition.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(decomp[0])); w.writeheader(); w.writerows(decomp)
    lidar = []
    for mode, tag in ((0, "dev85_k0_serial"), (1, "dev85_k1"),
                      (2, "dev85_k2"), (3, "dev85_k3_retry2")):
        event_path = root / "runs" / f"eskf_ndt_omp_{tag}" / "primary_events.csv"
        events = read_csv(event_path) if event_path.exists() else []
        n_lidar = sum(r.get("source", "").upper() in ("LIDAR", "LIDAR_MATCH") for r in events)
        lidar.append({"run_tag": tag, "candidate_mode": mode,
                      "lidar_measurement_events": n_lidar,
                      "outage_decision": "NOT_IDENTIFIABLE_NO_LIDAR_EVENTS" if n_lidar == 0 else "OBSERVED",
                      "recovery_result": "NOT_RUN" if n_lidar == 0 else "REQUIRES_HEADER_WINDOW_PAIRING"})
    with (args.out / "lidar_outage_results.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(lidar[0])); w.writeheader(); w.writerows(lidar)
    with (args.out / "lidar_recovery_results.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(lidar[0])); w.writeheader(); w.writerows(lidar)
    print(json.dumps({"horizon_rows": len(rows), "gain_modes": len(decomp),
                      "lidar_outage_rows": len(lidar)}, indent=2))


if __name__ == "__main__":
    main()
