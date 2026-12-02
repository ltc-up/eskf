#!/usr/bin/env python3
"""Summarize I8-B2a causal Converter/filter/decimation/time-alignment runs."""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

from analyze_i8a4 import load_states, mode_window_metrics, norm_rows, pct

WINDOWS = [(836., 870.), (888., 910.), (921.214946, 941.214946),
           (974., 1000.), (1025., 1075.), (1121.214946, 1141.214946)]


def read_csv(path):
    with Path(path).open(newline="") as stream:
        return list(csv.DictReader(stream))


def merge_csv(paths, output):
    header = None
    with Path(output).open("w", newline="") as out:
        for path in paths:
            with Path(path).open(newline="") as src:
                first = src.readline()
                if header is None:
                    header = first
                    out.write(first)
                elif first != header:
                    raise RuntimeError(f"CSV header mismatch: {path}")
                for line in src:
                    if line.strip():
                        out.write(line)


def merge_mode_csv(run_modes, output, reference_mode=None):
    header = None
    with Path(output).open("w", newline="") as out:
        for mode, path in run_modes:
            with Path(path).open(newline="") as src:
                reader = csv.DictReader(src)
                if header is None:
                    header = reader.fieldnames
                    out.write(",".join(header) + "\n")
                elif reader.fieldnames != header:
                    raise RuntimeError(f"CSV header mismatch: {path}")
                for row in reader:
                    if row.get("mode") == mode or (reference_mode == mode and row.get("mode") == "A_REFERENCE"):
                        out.write(",".join(row[k] for k in header) + "\n")


def corr_lag(t, reference, candidate, max_ms=200):
    if len(t) < 100 or np.std(reference) < 1e-8 or np.std(candidate) < 1e-8:
        return math.nan, math.nan
    best = (-math.inf, 0)
    for lag in range(-max_ms, max_ms + 1, 1):
        shift = lag / 1000.
        a = np.interp(t, t, reference)
        b = np.interp(t + shift, t, candidate, left=np.nan, right=np.nan)
        valid = np.isfinite(b)
        if valid.sum() < 100:
            continue
        corr = float(np.corrcoef(a[valid], b[valid])[0, 1])
        if corr > best[0]:
            best = corr, lag
    return float(best[1]), float(best[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", type=Path, help="directory containing A,V1H,ADS,V1HDS,V1 outputs")
    ap.add_argument("seed_ns", type=int)
    ap.add_argument("outdir", type=Path)
    args = ap.parse_args()
    args.outdir.mkdir(parents=True, exist_ok=True)
    modes = ["A", "V1H", "ADS", "V1HDS", "V1"]
    state_files = [args.runs / f"{mode}.states.csv" for mode in modes]
    event_files = [args.runs / f"{mode}.events.csv" for mode in modes]
    update_files = [args.runs / f"{mode}.updates.csv" for mode in modes]
    velocity_files = [args.runs / f"{mode}.velocity.csv" for mode in modes]
    merged_states = args.outdir / "states_merged.csv"
    merged_events = args.outdir / "events_merged.csv"
    merged_updates = args.outdir / "updates_merged.csv"
    merged_velocity = args.outdir / "velocity_merged.csv"
    run_modes = [(mode, args.runs / f"{mode}.states.csv") for mode in modes]
    merge_mode_csv(run_modes, merged_states, reference_mode="A")
    merge_mode_csv([(mode, args.runs / f"{mode}.events.csv") for mode in modes], merged_events,
                   reference_mode="A")
    merge_mode_csv([(mode, args.runs / f"{mode}.updates.csv") for mode in modes], merged_updates,
                   reference_mode="A")
    merge_mode_csv([(mode, args.runs / f"{mode}.velocity.csv") for mode in modes], merged_velocity)
    states, cov = load_states(merged_states)
    if set(modes[1:]) - set(states) or "A_REFERENCE" not in states:
        raise RuntimeError(f"missing state modes: {sorted(states)}")

    metrics = []
    for begin, end in WINDOWS:
        reference = states["A_REFERENCE"][(states["A_REFERENCE"][:, 0] - args.seed_ns >= begin*1e9) &
                                             (states["A_REFERENCE"][:, 0] - args.seed_ns < end*1e9)]
        for mode in modes[1:]:
            data = states[mode]
            chosen = data[(data[:, 0] - args.seed_ns >= begin*1e9) &
                          (data[:, 0] - args.seed_ns < end*1e9)]
            if len(chosen) != len(reference) or not np.array_equal(chosen[:, 0], reference[:, 0]):
                raise RuntimeError(f"100Hz Header mismatch: {mode} {begin}:{end} ({len(chosen)} vs {len(reference)})")
        for state_mode in ["A_REFERENCE"] + modes[1:]:
            actual_mode = "A" if state_mode == "A_REFERENCE" else state_mode
            result, d, p, _ = mode_window_metrics(states[state_mode], cov[state_mode], begin, end,
                                                   args.seed_ns, reference if actual_mode != "A" else None)
            result["mode"] = actual_mode
            if actual_mode != "A":
                result["position_offset_vs_A_p95_m"] = pct(norm_rows(d[:, 3:6]-reference[:, 3:6]), 95)
                result["position_offset_vs_A_max_m"] = pct(norm_rows(d[:, 3:6]-reference[:, 3:6]), 100)
                result["velocity_offset_vs_A_p95_mps"] = pct(norm_rows(d[:, 6:9]-reference[:, 6:9]), 95)
                q = np.clip(np.abs(np.sum(d[:, 18:22]*reference[:, 18:22], axis=1)), 0., 1.)
                result["attitude_offset_vs_A_p95_rad"] = pct(2*np.arccos(q), 95)
            metrics.append(result)

    updates = read_csv(merged_updates)
    event_rows = read_csv(merged_events)
    source_by_event = {(r["mode"], r["stamp_ns"]): r["source"] for r in event_rows}
    for row in updates:
        if "source" in row and row["source"]:
            continue
        event_source = source_by_event.get((row["mode"], row["stamp_ns"]))
        if event_source:
            row["source"] = event_source
        elif row["mode"] == "V1":
            row["source"] = "KISTLER_FILTERED_AT_IMU_HEADER"
        elif row["mode"] == "V1H":
            row["source"] = "KISTLER_FILTERED_HEADER"
        elif row["mode"] == "ADS":
            row["source"] = "KISTLER_RAW_DECIMATED"
        elif row["mode"] == "V1HDS":
            row["source"] = "KISTLER_FILTERED_DECIMATED"
        else:
            row["source"] = "A_EVENT_SOURCE_UNAVAILABLE"
    update_summary = []
    for begin, end in WINDOWS:
        for mode in ["A", "V1H", "ADS", "V1HDS", "V1"]:
            in_window = [r for r in updates if r["mode"] == mode and
                         begin <= (int(r["stamp_ns"])-args.seed_ns)*1e-9 < end]
            for source in sorted({r["source"] for r in in_window}):
                selected = [r for r in in_window if r["source"] == source]
                lat = np.abs([float(r["dp_base_body_y"]) for r in selected])
                update_summary.append({"start_s": begin, "end_s": end, "mode": mode,
                    "source": source, "attempted": len(selected),
                    "accepted": sum(r["accepted"] == "1" for r in selected),
                    "pure_update_body_lateral_abs_p95_m": pct(lat, 95),
                    "pure_update_body_lateral_abs_p99_m": pct(lat, 99),
                    "pure_update_body_lateral_abs_max_m": pct(lat, 100),
                    "nis_p95": pct([float(r["nis"]) for r in selected], 95)})

    event_summary = []
    for begin, end in WINDOWS:
        for mode in ["A", "V1H", "ADS", "V1HDS", "V1"]:
            for source in sorted({r["source"] for r in event_rows if r["mode"] == mode}):
                chosen = [r for r in event_rows if r["mode"] == mode and r["source"] == source and
                          begin <= (int(r["stamp_ns"])-args.seed_ns)*1e-9 < end]
                if chosen:
                    event_summary.append({"start_s": begin, "end_s": end, "mode": mode,
                        "source": source, "attempted": len(chosen),
                        "accepted": sum(r["accepted"] == "1" for r in chosen),
                        "fused": sum(r["fused"] == "1" for r in chosen),
                        "nis_p95": pct([float(r["nis"]) for r in chosen], 95)})

    velocity_rows = read_csv(merged_velocity)
    velocity_summary = []
    for mode in modes[1:]:
        rows = [r for r in velocity_rows if r["mode"] == mode]
        ages = np.asarray([float(r["age_ms"]) for r in rows if r["age_ms"]])
        ids = [r["physical_id"] for r in rows]
        velocity_summary.append({"mode": mode, "fused_events": len(rows),
            "unique_physical_ids": len(set(ids)), "duplicate_physical_id_count": len(ids)-len(set(ids)),
            "age_p50_ms": pct(ages, 50) if len(ages) else 0,
            "age_p95_ms": pct(ages, 95) if len(ages) else 0,
            "age_max_ms": pct(ages, 100) if len(ages) else 0,
            "accepted": sum(r["accepted"] == "1" for r in rows)})

    dynamics = []
    # Same physical Kistler Headers permit direct raw-vs-filtered characterization.
    for axis in ("x", "y"):
        rows = [r for r in velocity_rows if r["mode"] == "V1H" and r[f"used_v{axis}"] != ""]
        t = np.asarray([(int(r["measurement_stamp_ns"])-args.seed_ns)*1e-9 for r in rows])
        raw = np.asarray([float(r[f"raw_v{axis}"]) for r in rows])
        filtered = np.asarray([float(r[f"filtered_v{axis}"]) for r in rows])
        if len(t) > 10:
            lag, corr = corr_lag(t, raw, filtered)
            dynamics.append({"axis": axis, "samples": len(t), "raw_step_abs_p95_mps": pct(np.abs(np.diff(raw)),95),
                "filtered_step_abs_p95_mps": pct(np.abs(np.diff(filtered)),95),
                "raw_filter_peak_corr_lag_ms": lag, "peak_correlation": corr,
                "filtered_minus_raw_rms_mps": float(np.sqrt(np.mean((filtered-raw)**2)))})

    output = {"windows": metrics, "pure_updates": update_summary, "events": event_summary,
              "velocity_use": velocity_summary, "filter_dynamics": dynamics}
    (args.outdir / "I8B2A_METRICS.json").write_text(json.dumps(output, indent=2)+"\n")
    with (args.outdir / "I8B2A_METRICS.csv").open("w", newline="") as f:
        fields = sorted({k for row in metrics for k in row})
        writer = csv.DictWriter(f, fieldnames=fields); writer.writeheader(); writer.writerows(metrics)
    print(json.dumps({"metrics": [{k: r[k] for k in ("window_start_s", "mode", "lateral_step_abs_p95_m",
        "position_velocity_resid_lateral_p95_m", "jerk_map_norm_p95_mps3", "position_offset_vs_A_p95_m")
        if k in r} for r in metrics], "velocity_use": velocity_summary, "filter_dynamics": dynamics}, indent=2))


if __name__ == "__main__":
    main()
