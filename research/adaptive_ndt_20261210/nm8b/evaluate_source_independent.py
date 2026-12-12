#!/usr/bin/env python3
"""Pair fixed-input independent Source align outputs with same-Header SIM-0 GT."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ORIGIN_NS = 1796629144183373000
WINDOWS = {"bend_302_304": (302.0, 304.0), "straight_315_317": (315.0, 317.0),
           "bend_356_358": (356.0, 358.0), "bend_370_372": (370.0, 372.0)}


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def summarize(rows):
    if not rows:
        return {"frames": 0}
    imp = np.asarray([r["abs_lateral_improvement_m"] for r in rows])
    return {"frames": len(rows), "all_arms_converged": all(r["converged"] for r in rows),
            "median_abs_lateral_improvement_m": float(np.median(imp)),
            "positive_frames": int(np.sum(imp > 0)), "negative_frames": int(np.sum(imp < 0)),
            "at_least_5cm_frames": int(np.sum(imp >= .05)),
            "source_hash_reproduction_frames": int(sum(r["source08_hash_matches_capture"] for r in rows)),
            "median_xy_improvement_m": float(np.median([r["xy_improvement_m"] for r in rows])),
            "median_abs_yaw_improvement_deg": float(np.median([r["abs_yaw_improvement_deg"] for r in rows])),
            "median_total_frontend_ms": float(np.median([r["candidate_total_frontend_ms"] for r in rows]))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--align", type=Path, required=True)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--out-csv", type=Path, required=True)
    ap.add_argument("--out-json", type=Path, required=True)
    a = ap.parse_args()
    gt = read(a.gt)
    gt_t = np.asarray([int(r["header_ns"]) * 1e-9 for r in gt])
    gt_p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in gt])
    gt_r = Slerp(gt_t, Rotation.from_quat([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in gt]))
    identity = {int(r["physical_frame_id"]): r for r in read(a.manifest)}
    by = {}
    for r in read(a.align):
        by.setdefault(int(r["frame"]), {})[r["arm"]] = r
    paired, summaries = [], {}
    for frame, arms in sorted(by.items()):
        mid = identity[frame]
        stamp = int(mid["header_ns"]); t = stamp * 1e-9
        gi = int(np.searchsorted(gt_t, t).clip(1, len(gt_t)-1))
        alpha = (t - gt_t[gi-1]) / (gt_t[gi] - gt_t[gi-1])
        pgt = gt_p[gi-1] * (1-alpha) + gt_p[gi] * alpha
        qgt = gt_r([t])[0]
        fwd = qgt.apply([1.,0.,0.]); fwd[2] = 0.; fwd /= np.linalg.norm(fwd)
        lat = np.array([-fwd[1], fwd[0], 0.])
        offset=(stamp-ORIGIN_NS)*1e-9
        window=next((name for name,(lo,hi) in WINDOWS.items() if lo <= offset < hi), "outside_registered_window")
        def metrics(r):
            p=np.array([float(r[f"final_{k}"]) for k in "xyz"])
            q=Rotation.from_quat([float(r[f"final_q{k}"]) for k in "xyzw"])
            e=p-pgt
            return {"lateral_signed_m":float(e@lat),"longitudinal_signed_m":float(e@fwd),
                    "xy_m":float(np.linalg.norm(e[:2])),
                    "yaw_signed_deg":float(np.degrees(wrap((qgt.inv()*q).as_euler('xyz')[2])))}
        base=arms["source08_cap42"]; bm=metrics(base)
        for arm, r in arms.items():
            m=metrics(r)
            rec={"frame":frame,"header_ns":stamp,"offset_from_raw_gt_origin_s":offset,"window":window,
                 "arm":arm,"seed":int(r["seed"]),"source_n":int(r["source_n"]),
                 "voxel_n":int(r["voxel_n"]),"converged":bool(int(r["converged"])),
                 "iterations":int(r["iterations"]),"fitness":float(r["fitness"]),
                 "align_ms":float(r["align_ms"]),"total_frontend_ms":float(r["total_frontend_ms"]),
                 "source_hash_fnv64":r["source_hash_fnv64"],
                 "source08_hash_matches_capture":base["source_hash_fnv64"]==mid["source_hash_fnv64"],
                 "expected_capture_source_points":int(mid["source_points"]),**m,
                 "baseline_source08_n":int(base["source_n"]),
                 "baseline_source08_converged":bool(int(base["converged"])),
                 "abs_lateral_improvement_m":abs(bm["lateral_signed_m"])-abs(m["lateral_signed_m"]),
                 "xy_improvement_m":bm["xy_m"]-m["xy_m"],
                 "abs_yaw_improvement_deg":abs(bm["yaw_signed_deg"])-abs(m["yaw_signed_deg"]),
                 "equal_point_count_to_baseline":int(r["source_n"])==int(base["source_n"])}
            paired.append(rec)
    with a.out_csv.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(paired[0]));w.writeheader();w.writerows(paired)
    for arm in sorted({r["arm"] for r in paired}):
        groups={}
        for window in WINDOWS:
            groups[window]=summarize([r for r in paired if r["arm"]==arm and r["window"]==window])
        groups["all_registered"] = summarize([r for r in paired if r["arm"]==arm and r["window"]!="outside_registered_window"])
        summaries[arm]=groups
    base_rows=[r for r in paired if r["arm"]=="source08_cap42"]
    all_base_hash=all(r["source_hash_fnv64"]==identity[r["frame"]]["source_hash_fnv64"] and
                      r["source_n"]==r["expected_capture_source_points"] for r in base_rows)
    out={"status":"TOOLCHAIN_QUALIFIED_PENDING_CANDIDATE_CLASSIFICATION" if all_base_hash else "ENGINEERING_INVALID_SOURCE08_REPRODUCTION",
         "source08_exact_capture_reproduction_all_frames":all_base_hash,
         "frames":len(base_rows),"arms":summaries,
         "window_definitions_s_from_raw_gt_origin":WINDOWS,
         "note":"Per-frame paired screen only. Source08 hash match validates reconstructed historical front-end Source. source02_equal08 isolates leaf geometry at equal point count; seeds7/123 quantify capped random-sampling sensitivity. Not a 20Hz qualification."}
    a.out_json.write_text(json.dumps(out,indent=2)+"\n")
    print(json.dumps(out,indent=2))


if __name__=="__main__":
    main()
