#!/usr/bin/env python3
"""Audit actual Header-scoped Kistler gain masks and event-level correction size."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def vec(text):
    return np.asarray([float(x) for x in text.split(";") if x], dtype=float)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--events",type=Path,required=True)
    ap.add_argument("--mode",type=int,required=True)
    ap.add_argument("--window-id",required=True)
    ap.add_argument("--start-ns",type=int,required=True)
    ap.add_argument("--end-ns",type=int,required=True)
    ap.add_argument("--out-csv",type=Path,required=True)
    ap.add_argument("--out-json",type=Path,required=True)
    a=ap.parse_args()
    raw=[r for r in read(a.events) if r["source"]=="KISTLER"]
    # DelayedReplay can revise a retained event. Keep the last final line per ID
    # rather than counting replay executions as independent observations.
    by_id={}
    for r in raw: by_id[(r["event_id"],r["header_ns"])]=r
    rows=[]
    for r in by_id.values():
        stamp=int(r["header_ns"])
        active=a.start_ns<=stamp<a.end_ns
        expected=((0x1c if a.mode&1 else 0)|(0xe00 if a.mode&2 else 0)) if active else 0
        if "s0_applied_gain_rows" not in r:
            applied=None
        else:
            applied=int(r["s0_applied_gain_rows"])
        inn=vec(r["s0_innovation"])
        gain=vec(r["s0_applied_K"])
        raw_gain=vec(r["s0_raw_K"])
        correction=(gain.reshape(15,-1)@inn) if gain.size and inn.size else np.full(15,np.nan)
        raw_correction=(raw_gain.reshape(15,-1)@inn) if raw_gain.size and inn.size else np.full(15,np.nan)
        held=int(r["s0_held_imu_stamp_ns"])
        rows.append({"event_id":r["event_id"],"header_ns":stamp,"window_id":a.window_id,
                     "gain_active_by_header":active,"expected_gain_rows":expected,
                     "logged_gain_rows":applied,"gain_policy_matches":applied==expected,
                     "accepted":r["s0_accepted"],"reason":r["s0_reason"],
                     "held_imu_stamp_ns":held,"held_minus_kistler_ms":(held-stamp)*1e-6,
                     "raw_attitude_delta_norm":float(np.linalg.norm(raw_correction[6:9])) if np.isfinite(raw_correction).all() else np.nan,
                     "applied_attitude_delta_norm":float(np.linalg.norm(correction[6:9])) if np.isfinite(correction).all() else np.nan,
                     "raw_bg_delta_norm":float(np.linalg.norm(raw_correction[9:12])) if np.isfinite(raw_correction).all() else np.nan,
                     "applied_bg_delta_norm":float(np.linalg.norm(correction[9:12])) if np.isfinite(correction).all() else np.nan})
    with a.out_csv.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    active=[r for r in rows if r["gain_active_by_header"]]
    outside=[r for r in rows if not r["gain_active_by_header"]]
    def stats(v):
        v=np.asarray(v,dtype=float);v=v[np.isfinite(v)]
        return {"n":len(v),"median":float(np.median(v)) if len(v) else None,
                "p95":float(np.percentile(v,95)) if len(v) else None,
                "max":float(np.max(v)) if len(v) else None}
    summary={"mode":a.mode,"window_id":a.window_id,"window_ns":[a.start_ns,a.end_ns],
             "unique_kistler_events":len(rows),"unique_events_in_window":len(active),
             "active_mask_matches":sum(bool(r["gain_policy_matches"]) for r in active),
             "all_events_mask_matches":all(bool(r["gain_policy_matches"]) for r in rows),
             "active_accepted_events":sum(r["accepted"]=="1" for r in active),
             "held_minus_kistler_ms_all":stats([r["held_minus_kistler_ms"] for r in rows]),
             "held_minus_kistler_ms_active":stats([r["held_minus_kistler_ms"] for r in active]),
             "active_raw_attitude_delta_rad":stats([r["raw_attitude_delta_norm"] for r in active]),
             "active_applied_attitude_delta_rad":stats([r["applied_attitude_delta_norm"] for r in active]),
             "active_raw_bg_delta_rad_s":stats([r["raw_bg_delta_norm"] for r in active]),
             "active_applied_bg_delta_rad_s":stats([r["applied_bg_delta_norm"] for r in active]),
             "outside_applied_attitude_delta_rad":stats([r["applied_attitude_delta_norm"] for r in outside]),
             "classification":"VALID_POSITIVE_POLICY_AUDIT" if len(active)>0 and all(bool(r["gain_policy_matches"]) for r in rows) else "ENGINEERING_INVALID_POLICY"}
    a.out_json.write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary,indent=2))


if __name__=="__main__":main()
