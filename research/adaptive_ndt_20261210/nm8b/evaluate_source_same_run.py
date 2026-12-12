#!/usr/bin/env python3
"""Re-pair NM8 capped-Source outputs against the same-run 0.8 m control."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_csv(path: Path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def evaluate(row, gt):
    p = np.array([float(row[f"final_{a}"]) for a in "xyz"])
    pg = np.array([float(gt[f"gt_{a}"]) for a in "xyz"])
    q = Rotation.from_quat([float(row[f"final_q{a}"]) for a in "xyzw"])
    qg = Rotation.from_quat([float(gt[f"gt_q{a}"]) for a in "xyzw"])
    forward = qg.apply([1.0, 0.0, 0.0])
    forward[2] = 0.0
    forward /= np.linalg.norm(forward)
    lateral = np.array([-forward[1], forward[0], 0.0])
    e = p - pg
    return {"lateral_signed_m": float(e @ lateral),
            "longitudinal_signed_m": float(e @ forward),
            "xy_m": float(np.linalg.norm(e[:2])),
            "yaw_signed_deg": float(np.degrees(wrap((qg.inv() * q).as_euler("xyz")[2])))}


def summarize(rows):
    out = {"frames": len(rows)}
    if not rows:
        return out
    for key in ("improvement_abs_lateral_m", "xy_improvement_m", "abs_yaw_improvement_deg"):
        vals = np.asarray([r[key] for r in rows])
        out[key] = {"median": float(np.median(vals)), "positive": int(np.sum(vals > 0)),
                    "negative": int(np.sum(vals < 0)),
                    "at_least_5cm": int(np.sum(vals >= 0.05)) if "deg" not in key else None}
    out["converged"] = int(sum(int(r["converged"]) for r in rows))
    out["source_points_median"] = float(np.median([int(r["source_n"]) for r in rows]))
    out["total_frontend_ms_median"] = float(np.median([float(r["total_frontend_ms"]) for r in rows]))
    windows = {}
    for w in sorted({r["window"] for r in rows}):
        wr = [r for r in rows if r["window"] == w]
        v = np.asarray([r["improvement_abs_lateral_m"] for r in wr])
        windows[str(w)] = {"n": len(wr), "median_abs_lateral_improvement_m": float(np.median(v)),
                           "positive": int(np.sum(v > 0)), "negative": int(np.sum(v < 0)),
                           "at_least_5cm": int(np.sum(v >= 0.05))}
    out["by_window"] = windows
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, required=True, help="NM8 external result directory")
    ap.add_argument("--gt", type=Path, required=True, help="E1 gt_pairs.csv")
    ap.add_argument("--old-nm6", type=Path, required=True, help="NM6 full_align.csv")
    ap.add_argument("--old-nm7", type=Path, required=True, help="NM7 source_remaining_align.csv")
    a = ap.parse_args()
    root = a.root
    gt = {int(r["frame"]): r for r in read_csv(a.gt)}
    manifest = {int(r["physical_frame_id"]): r for r in read_csv(root / "source_cap_manifest_69.csv")}
    inputs = read_csv(root / "source_cap_align_69.csv")
    old = {}
    for path in (a.old_nm6, a.old_nm7):
        for row in read_csv(path):
            if row.get("arm") == "archive08":
                old.setdefault(int(row["frame"]), row)
    grouped = {}
    for row in inputs:
        grouped.setdefault(int(row["frame"]), {})[row["arm"]] = row
    paired, consistency = [], []
    for frame, arms in sorted(grouped.items()):
        if "source08" not in arms:
            raise RuntimeError(f"same-run source08 baseline missing for frame {frame}")
        ref = evaluate(arms["source08"], gt[frame])
        for arm, row in arms.items():
            met = evaluate(row, gt[frame])
            paired.append({"frame": frame, "window": int(gt[frame]["window"]), "arm": arm,
                           "header_ns": manifest[frame]["header_ns"], "source_n": int(row["source_n"]),
                           "converged": int(row["converged"]), "iterations": int(row["iterations"]),
                           "fitness": float(row["fitness"]), "align_ms": float(row["align_ms"]),
                           "total_frontend_ms": float(row["total_frontend_ms"]), **met,
                           "same_run_source08_signed_lateral_m": ref["lateral_signed_m"],
                           "improvement_abs_lateral_m": abs(ref["lateral_signed_m"]) - abs(met["lateral_signed_m"]),
                           "xy_improvement_m": ref["xy_m"] - met["xy_m"],
                           "abs_yaw_improvement_deg": abs(ref["yaw_signed_deg"]) - abs(met["yaw_signed_deg"])})
        old_row = old.get(frame)
        old_metrics = evaluate(old_row, gt[frame]) if old_row else None
        consistency.append({"frame": frame, "window": int(gt[frame]["window"]),
                            "same_run_source08_abs_lateral_m": abs(ref["lateral_signed_m"]),
                            "archive08_abs_lateral_m": abs(old_metrics["lateral_signed_m"]) if old_metrics else None,
                            "same_run_minus_archive08_abs_lateral_m": abs(ref["lateral_signed_m"]) - abs(old_metrics["lateral_signed_m"]) if old_metrics else None,
                            "same_run_source08_points": int(arms["source08"]["source_n"]),
                            "archive08_points": int(old_row["source_n"]) if old_row else None,
                            "same_run_source08_match_xy": [float(arms["source08"][f"final_{k}"]) for k in "xy"],
                            "archive08_match_xy": [float(old_row[f"final_{k}"]) for k in "xy"] if old_row else None})
    for name, rows in (("source_same_run_paired.csv", paired), ("source_same_run_consistency.csv", consistency)):
        with (root / name).open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summaries = {arm: summarize([r for r in paired if r["arm"] == arm])
                 for arm in sorted({r["arm"] for r in paired})}
    old_delta = np.asarray([r["same_run_minus_archive08_abs_lateral_m"] for r in consistency
                            if r["same_run_minus_archive08_abs_lateral_m"] is not None])
    result = {"status": "VALID_NEGATIVE_OR_SMALL_SIGNAL",
              "baseline": "same-run source08 rows; archive08 retained only as repeatability/context check",
              "n_frames": len(consistency),
              "same_run_vs_archive08_abs_lateral_difference_m": {
                  "median": float(np.median(old_delta)), "p95_abs": float(np.percentile(np.abs(old_delta), 95)),
                  "max_abs": float(np.max(np.abs(old_delta))),
                  "point_count_equal_frames": int(sum(r["same_run_source08_points"] == r["archive08_points"] for r in consistency))},
              "arms": summaries, "independent_windows": False,
              "note": "This corrects the prior evaluator's use of archive08 as the primary baseline. These 69 frames remain a seven-short-window screen, not independent continuous validation."}
    (root / "source_same_run_recheck.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
