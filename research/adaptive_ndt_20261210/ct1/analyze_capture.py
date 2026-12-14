#!/usr/bin/env python3
"""Evaluate CT0/CT-D/CT1/CT3 from a causal online capture and SIM-1 GT.

The state sample list is reconstructed only from event-order checkpoints. The
caller must provide a high-rate output trace carrying state Header, latest
consumed event ID, and event frontier at each query. This script rejects the
legacy now()-stamped diagnostics CSV instead of silently treating it as state
time.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ct1_trajectory import Pose, ct0, ct_d, ct1, ct3


def read_csv(path: Path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def quantile_dict(a):
    a = np.asarray(a, dtype=float)
    return {"count": int(a.size), "rmse": float(np.sqrt(np.mean(a*a))),
            "p50": float(np.quantile(a, .5)), "p95": float(np.quantile(a, .95)),
            "p99": float(np.quantile(a, .99)), "max": float(np.max(a))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture", type=Path, required=True,
                    help="high-rate query stream CSV with event_id and state_header_ns")
    ap.add_argument("--events", type=Path, required=True,
                    help="same-run ordered event CSV with event_id/frontier and full states")
    ap.add_argument("--gt", type=Path, required=True,
                    help="GT CSV with header_ns, px,py,pz,qx,qy,qz,qw")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--lag-ms", type=float, default=40)
    ap.add_argument("--window-ms", type=float, default=200)
    args = ap.parse_args()
    cap = read_csv(args.capture)
    required = {"state_header_ns", "event_id", "frontier_ns", "arrival_steady_ns",
                "px", "py", "pz", "vx", "vy", "vz", "qx", "qy", "qz", "qw"}
    if not cap or not required.issubset(cap[0]):
        raise SystemExit(f"capture missing required causal fields: {sorted(required-set(cap[0] if cap else []))}")
    events = read_csv(args.events)
    # Each row is a complete state version after the event. Only rows up to the
    # sample's latest consumed event can enter its fit.
    event_states = []
    for r in events:
        if not r.get("event_id") or not r.get("state_header_ns"):
            continue
        q = np.array([float(r[k]) for k in ("qx", "qy", "qz", "qw")])
        event_states.append(Pose(int(r["state_header_ns"]),
            np.array([float(r[k]) for k in ("px", "py", "pz")]), q,
            np.array([float(r[k]) for k in ("vx", "vy", "vz")]),
            int(r["event_id"]), int(r.get("version", 0) or 0)))
    gt = read_csv(args.gt)
    gt_t = np.array([int(r["header_ns"]) for r in gt], dtype=np.int64)
    gt_p = np.array([[float(r[k]) for k in ("px", "py", "pz")] for r in gt])
    gt_q = Rotation.from_quat(np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in gt]))
    methods = {k: [] for k in ("CT0", "CT-D", "CT1", "CT3")}
    rows = []
    for sample in cap:
        now_ns = int(sample["state_header_ns"])
        visible = [e for e in event_states if e.event_id <= int(sample["event_id"])
                   and e.stamp_ns <= int(sample["frontier_ns"])]
        if not visible:
            continue
        base = ct0(visible, now_ns)
        delay = int(args.lag_ms * 1e6)
        d = ct_d(visible, now_ns, args.lag_ms*1e-3)
        c1 = ct1(visible, now_ns, args.lag_ms*1e-3, args.window_ms*1e-3)
        c3 = ct3(visible, now_ns, args.lag_ms*1e-3, args.window_ms*1e-3)
        candidates = {"CT0": (base, now_ns), "CT-D": (d, now_ns-delay),
                     "CT1": (c1, now_ns-delay), "CT3": (c3, now_ns-delay)}
        out = {"state_header_ns": now_ns, "latest_event_id": sample["event_id"],
               "frontier_ns": sample["frontier_ns"]}
        for name, (q, score_t) in candidates.items():
            if q is None:
                continue
            j = int(np.searchsorted(gt_t, score_t))
            if j == 0 or j >= len(gt_t):
                continue
            a, b = j-1, j
            alpha = (score_t-gt_t[a])/(gt_t[b]-gt_t[a])
            p_gt = (1-alpha)*gt_p[a]+alpha*gt_p[b]
            from scipy.spatial.transform import Slerp
            q_gt = Slerp([0., 1.], Rotation.from_quat([gt_q[a].as_quat(), gt_q[b].as_quat()]))([alpha])[0]
            ep = q.p-p_gt
            er = (q_gt.inv()*Rotation.from_quat(q.q_xyzw)).as_rotvec()
            methods[name].append((np.linalg.norm(ep[:2]), ep[0], ep[1], np.linalg.norm(er),
                                  q.stamp_ns, q.sample_count))
            out[name+"_xy_error_m"] = float(np.linalg.norm(ep[:2]))
            out[name+"_yaw_error_deg"] = float(np.degrees(er[2]))
            out[name+"_query_ns"] = q.stamp_ns
            out[name+"_samples"] = q.sample_count
        rows.append(out)
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out/"per_query.csv").open("w", newline="") as f:
        fields = sorted({k for r in rows for k in r})
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader(); w.writerows(rows)
    summary = {name: {"xy": quantile_dict([x[0] for x in values]),
                      "x": quantile_dict([x[1] for x in values]),
                      "y": quantile_dict([x[2] for x in values]),
                      "rotation_rad": quantile_dict([x[3] for x in values]),
                      "queries": len(values)} for name, values in methods.items() if values}
    (args.out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")


if __name__ == "__main__": main()
