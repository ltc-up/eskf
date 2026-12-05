#!/usr/bin/env python3
"""Summarize I10-P2 NDT/GICP profiler CSV files without mixing score semantics."""
import csv
import json
import math
import statistics
import sys
from pathlib import Path


def finite(values):
    out = []
    for value in values:
        try:
            x = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(x):
            out.append(x)
    return out


def pct(values, p):
    if not values:
        return None
    data = sorted(values)
    return data[min(len(data) - 1, math.ceil(p / 100 * len(data)) - 1)]


def summarize(path):
    rows = list(csv.DictReader(path.open(newline="")))
    if not rows:
        return {"file": str(path), "count": 0}
    out = {"file": str(path), "count": len(rows),
           "backend": sorted({r.get("backend", "") for r in rows}),
           "valid_count": sum(r.get("measurement_valid") == "1" for r in rows),
           "converged_count": sum(r.get("converged") == "1" for r in rows),
           "exit_reasons": {}, "queue_drop_total_max": max((int(float(r.get("queue_drop_total") or 0)) for r in rows), default=0)}
    for r in rows:
        key = r.get("exit_reason", "")
        out["exit_reasons"][key] = out["exit_reasons"].get(key, 0) + 1
    fields = ["input_interval_ms", "processed_interval_ms", "preprocess_ms", "align_ms",
              "matching_total_ms", "source_tree_ms", "source_covariance_ms",
              "target_build_ms", "target_tree_ms", "target_covariance_ms",
              "optimization_ms", "h2d_ms", "gpu_elapsed_ms", "synchronize_ms",
              "pcl_fit_ms", "target_age_ms", "seed_dt_ms"]
    out["timing_ms_or_age_ms"] = {}
    for field in fields:
        vals = finite(r.get(field) for r in rows)
        if vals:
            out["timing_ms_or_age_ms"][field] = {
                "p50": pct(vals, 50), "p95": pct(vals, 95), "p99": pct(vals, 99),
                "max": max(vals), "over_50ms_fraction": sum(x > 50 for x in vals) / len(vals),
            }
    hits = [r.get("target_cache_hit") == "1" for r in rows if r.get("target_cache_hit") in ("0", "1")]
    if hits:
        out["target_cache"] = {"rows_with_flag": len(hits), "hit_count": sum(hits), "hit_fraction": sum(hits) / len(hits)}
    ratios = finite(r.get("correspondence_ratio") for r in rows)
    if ratios:
        out["correspondence_ratio"] = {"p50": pct(ratios, 50), "p95": pct(ratios, 95), "min": min(ratios)}
    return out


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: summarize_profile.py <profile.csv> [...]")
    for arg in sys.argv[1:]:
        print(json.dumps(summarize(Path(arg)), indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
