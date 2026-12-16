#!/usr/bin/env python3
"""Quantify FA8 shadow interpolation error using synchronized native/shadow rows."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def read_rows(path: Path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def interp(t, p, q, target):
    hi = min(int(np.searchsorted(t, target, side="left")), len(t) - 1)
    lo = max(0, hi - 1)
    if target < t[0] or target > t[-1]:
        raise ValueError("target outside trace")
    a = 0.0 if lo == hi else (target - t[lo]) / (t[hi] - t[lo])
    pos = p[lo] * (1 - a) + p[hi] * a
    rr = Rotation.from_quat(q[[lo, hi]])
    rot = rr[0] if lo == hi else Slerp(t[[lo, hi]].astype(float), rr)([float(target)])[0]
    return pos, rot, min(target - t[lo], t[hi] - target), int(t[lo]), int(t[hi])


def gt_at(t, p, q, target):
    pos, rot, *_ = interp(t, p, q, target)
    return pos, rot


def lateral(p, rot, gt_p, gt_r, lever):
    d = p - rot.apply(lever) - gt_p
    f = gt_r.apply([1., 0., 0.]); f[2] = 0.; f /= np.linalg.norm(f)
    left = np.array([-f[1], f[0], 0.])
    return float(d @ left), float(np.linalg.norm(d[:2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs-json", type=Path, required=True)
    ap.add_argument("--dynamic-csv", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--lever-xyz", type=float, nargs=3, required=True)
    ap.add_argument("--output", type=Path, required=True)
    a = ap.parse_args()
    g = read_rows(a.gt)
    gt_t = np.asarray([int(r["header_ns"]) for r in g], dtype=np.int64)
    gt_p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in g])
    gt_q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in g])
    runs = json.loads(a.runs_json.read_text())
    dynamic = read_rows(a.dynamic_csv)
    out, per_run = [], {}
    lever = np.asarray(a.lever_xyz, dtype=float)
    for name, run_text in runs.items():
        run = Path(run_text)
        raw_sr = read_rows(run / "shadow_trace.csv")
        # Ignore the pre-initialization callback row (zero Header/default state).
        sr = [r for r in raw_sr if int(r["n0_initialized"]) == 1 and
              int(r["s0_initialized"]) == 1 and int(r["state_stamp_n0"]) > 0 and
              int(r["state_stamp_s0"]) > 0]
        if len(sr) < 2:
            raise ValueError(f"{name}: fewer than two initialized paired callback rows")
        stn = np.asarray([int(r["state_stamp_n0"]) for r in sr], dtype=np.int64)
        sts = np.asarray([int(r["state_stamp_s0"]) for r in sr], dtype=np.int64)
        # Each callback row stores both branches, but intervention can make
        # their Estimate Headers differ. Preserve each branch's own time axis.
        npair = np.asarray([[float(r[f"x0_{i}"]) for i in range(3)] for r in sr])
        qnpair = np.asarray([[float(r[f"x0_{i}"]) for i in range(6, 10)] for r in sr])
        spair = np.asarray([[float(r[f"x1_{i}"]) for i in range(3)] for r in sr])
        qspair = np.asarray([[float(r[f"x1_{i}"]) for i in range(6, 10)] for r in sr])
        mrows = [r for r in read_rows(run / "state_trace.csv") if int(r["state_header_ns"]) > 0]
        mt = np.asarray([int(r["state_header_ns"]) for r in mrows], dtype=np.int64)
        mp = np.asarray([[float(r[k]) for k in ("px", "py", "pz")] for r in mrows])
        mq = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in mrows])
        selected = [r for r in dynamic if r["pair"] == name]
        dt = np.diff(stn) / 1e6
        ds_dt = np.diff(sts) / 1e6
        dm = np.diff(mt) / 1e6
        per_run[name] = {"diagnostic_horizons": len(selected), "raw_callback_rows": len(raw_sr),
                         "initialized_synchronized_rows": len(sr),
                         "native_shadow_header_mismatch_rows": int(np.count_nonzero(stn != sts)),
                         "native_minus_shadow_estimate_header_ms_p50_p95_max_abs": np.percentile(
                             np.abs(stn-sts)/1e6, [50, 95, 100]).tolist(),
                         "paired_trace_interval_ms_p50_p95_max": np.percentile(dt, [50, 95, 100]).tolist(),
                         "shadow_trace_interval_ms_p50_p95_max": np.percentile(ds_dt, [50, 95, 100]).tolist(),
                         "primary_trace_interval_ms_p50_p95_max": np.percentile(dm, [50, 95, 100]).tolist()}
        for r in selected:
            target = int(r["target_header_ns"])
            gp, gr = gt_at(gt_t, gt_p, gt_q, target)
            pn, rn, dn, ln, hn = interp(stn, npair, qnpair, target)
            ps, rs, ds, ls, hs = interp(sts, spair, qspair, target)
            pm, rm, dm_near, lm, hm = interp(mt, mp, mq, target)
            nlat, nxy = lateral(pn, rn, gp, gr, lever)
            slat, sxy = lateral(ps, rs, gp, gr, lever)
            mlat, mxy = lateral(pm, rm, gp, gr, lever)
            paired_improvement = abs(nlat) - abs(slat)
            old_improvement = float(r["abs_error_improvement_signed_lateral_m"])
            out.append({"pair": name, "anchor": r["anchor"], "horizon_s": r["requested_horizon_s"],
                        "target_header_ns": target, "n0_header_ns": int(stn[np.searchsorted(stn,target).clip(0,len(stn)-1)]),
                        "s0_header_ns": int(sts[np.searchsorted(sts,target).clip(0,len(sts)-1)]),
                        "paired_native_bracket_low_ns": ln, "paired_native_bracket_high_ns": hn,
                        "paired_shadow_bracket_low_ns": ls, "paired_shadow_bracket_high_ns": hs,
                        "paired_nearest_record_ms": min(target-ln, hn-target)/1e6,
                        "primary_trace_bracket_low_ns": lm, "primary_trace_bracket_high_ns": hm,
                        "primary_nearest_record_ms": min(target-lm, hm-target)/1e6,
                        "paired_native_lateral_m": nlat, "paired_shadow_lateral_m": slat,
                        "separate_trace_native_lateral_m": mlat,
                        "paired_lateral_abs_improvement_cm": paired_improvement*100,
                        "separate_trace_lateral_abs_improvement_cm": old_improvement*100,
                        "paired_minus_separate_improvement_cm": (paired_improvement-old_improvement)*100,
                        "primary_trace_vs_paired_native_lateral_cm": (mlat-nlat)*100,
                        "paired_native_xy_m": nxy, "paired_shadow_xy_m": sxy,
                        "paired_native_trace_sample_interval_ms": (hn-ln)/1e6,
                        "paired_shadow_trace_sample_interval_ms": (hs-ls)/1e6,
                        "primary_trace_sample_interval_ms": (hm-lm)/1e6,
                        "paired_shadow_nearest_record_ms": min(target-ls, hs-target)/1e6})
    a.output.parent.mkdir(parents=True, exist_ok=True)
    with a.output.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
    changes = np.asarray([x["paired_minus_separate_improvement_cm"] for x in out])
    summary = {"status": "VALID_SYNCHRONIZED_TRACE_DIAGNOSTIC", "rows": len(out), "per_run": per_run,
               "paired_minus_separate_lateral_improvement_cm_abs_p50_p95_max":
                   np.percentile(np.abs(changes), [50,95,100]).tolist(),
               "lateral_improvement_cm_p50_by_run": {name: float(np.median(
                   [x["paired_lateral_abs_improvement_cm"] for x in out if x["pair"] == name])) for name in runs},
               "timestamp_semantics": "state_stamp_s0 is shadow Estimate.x.stamp_ns; one callback trace row stores both n0 and s0, whose Estimate Header times can differ under intervention",
               "limitation": "the paired trace is sampled at 100ms native estimate-time cadence rather than every state update; each branch is interpolated on its own Estimate Header axis from the same callback rows, but unsaved higher-rate states cannot be recovered"}
    a.output.with_suffix(".json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
