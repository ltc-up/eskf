#!/usr/bin/env python3
"""Re-evaluate archived FA1 T8 phase endpoints against full-pose SIM-0 GT."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True)
    ap.add_argument("--phase-results", required=True)
    ap.add_argument("--capture-index", required=True)
    ap.add_argument("--output", required=True)
    a = ap.parse_args()
    gt_rows = list(csv.DictReader(open(a.gt, newline="")))
    t = np.asarray([int(r["header_ns"]) for r in gt_rows], dtype=np.int64)
    p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in gt_rows])
    q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in gt_rows])
    if np.any(np.diff(t) <= 0):
        raise ValueError("GT Header times must be strictly increasing")
    if not np.isfinite(p).all() or not np.isfinite(q).all():
        raise ValueError("non-finite GT pose")
    gt_rot = Rotation.from_quat(q)
    slerp = Slerp(t.astype(np.float64) * 1e-9, gt_rot)
    # The archived GT table is already transformed by the fixed SIM-1
    # NED/NWU -> ENU and local_origin -> base_link contract.
    tangents = np.gradient(p[:, :2], t.astype(np.float64) * 1e-9, axis=0)

    capture = {int(r["event_id"]): r for r in csv.DictReader(open(a.capture_index, newline=""))}
    src = json.load(open(a.phase_results))
    out = []
    for event in src["results"]:
        eid = int(event["event_id"])
        if eid not in capture:
            raise ValueError(f"event {eid} missing from frozen capture index")
        cr = capture[eid]
        hdr = int(event["header_ns"])
        if hdr != int(cr["header_ns"]):
            raise ValueError(f"event {eid} capture Header mismatch")
        idx = int(np.searchsorted(t, hdr))
        if idx == 0 or idx == len(t):
            raise ValueError(f"event {eid} outside GT support; no extrapolation")
        gap_ns = int(t[idx] - t[idx - 1])
        if gap_ns > 30_000_000:
            raise ValueError(f"event {eid} GT bracket too wide: {gap_ns} ns")
        ts = hdr * 1e-9
        frac = (hdr - int(t[idx - 1])) / gap_ns
        gt_p = p[idx - 1] + frac * (p[idx] - p[idx - 1])
        gt_q = slerp([ts]).as_quat()[0]
        v = tangents[idx - 1] + frac * (tangents[idx] - tangents[idx - 1])
        tangent = v / np.linalg.norm(v)
        lateral_axis = np.array([-tangent[1], tangent[0]])
        gt_r = Rotation.from_quat(gt_q)

        def metrics(pose, quat):
            d = np.asarray(pose, dtype=float) - gt_p
            along = float(np.dot(d[:2], tangent))
            lateral = float(np.dot(d[:2], lateral_axis))
            xy = float(np.linalg.norm(d[:2]))
            err_r = Rotation.from_quat(quat) * gt_r.inv()
            rpy = err_r.as_euler("xyz", degrees=True)
            return {"longitudinal_m": along, "lateral_m": lateral,
                    "xy_m": xy, "yaw_deg": float(rpy[2]),
                    "roll_deg": float(rpy[0]), "pitch_deg": float(rpy[1])}

        ndt = metrics(event["ndt_match_xyz"], event["ndt_match_quaternion_xyzw"])
        phases = []
        for phase in event["phases"]:
            align = phase["align"]
            phases.append({"phase": phase["phase"], "success": bool(align["success"]),
                           "iterations": int(align["iterations"]),
                           "pose": metrics(align["pose_xyz"], align["pose_qxyzw"]),
                           "xyz": align["pose_xyz"], "quaternion_xyzw": align["pose_qxyzw"]})
        vals_all = {name: [x["pose"][name] for x in phases]
                    for name in ("lateral_m", "longitudinal_m", "xy_m", "yaw_deg")}
        vals_success = {name: [x["pose"][name] for x in phases if x["success"]]
                        for name in ("lateral_m", "longitudinal_m", "xy_m", "yaw_deg")}
        spans_all = {name: float(max(x) - min(x)) for name, x in vals_all.items()}
        spans_success = {name: (float(max(x) - min(x)) if x else None)
                         for name, x in vals_success.items()}
        best = min(phases, key=lambda x: x["pose"]["lateral_m"] if x["success"] else float("inf"))
        worst = max(phases, key=lambda x: x["pose"]["lateral_m"] if x["success"] else -float("inf"))
        out.append({"event_id": eid, "physical_frame_id": int(cr["physical_frame_id"]),
                    "header_ns": str(hdr), "gt_bracket_ms": gap_ns / 1e6,
                    "source_points": int(cr["source_points"]), "map_hash_fnv64": cr["map_hash_fnv64"],
                    "gt_base_link_xyz": gt_p.tolist(), "gt_base_link_quaternion_xyzw": gt_q.tolist(),
                    "ndt_match": ndt, "phases": phases,
                    "phase_spans_all_terminal_endpoints": spans_all,
                    "phase_spans_success_only": spans_success,
                    "failed_phase_count": sum(not x["success"] for x in phases),
                    "best_lateral_phase": best["phase"], "worst_lateral_phase": worst["phase"],
                    "lateral_phase_range_vs_ndt_signed_m_all": [min(v["pose"]["lateral_m"] for v in phases) - ndt["lateral_m"],
                                                                  max(v["pose"]["lateral_m"] for v in phases) - ndt["lateral_m"]],
                    "lateral_absolute_error_gain_vs_ndt_m_all": [abs(ndt["lateral_m"]) - max(abs(v["pose"]["lateral_m"]) for v in phases),
                                                                  abs(ndt["lateral_m"]) - min(abs(v["pose"]["lateral_m"]) for v in phases)],
                    "lateral_absolute_error_gain_vs_ndt_m_success_only": [abs(ndt["lateral_m"]) - max(abs(v["pose"]["lateral_m"]) for v in phases if v["success"]),
                                                                            abs(ndt["lateral_m"]) - min(abs(v["pose"]["lateral_m"]) for v in phases if v["success"])]})
    report = {"classification": "VALID_POSITIVE" if out else "INSUFFICIENT_EVIDENCE",
              "contract": "same Header, no extrapolation; archived GT map_base already uses the fixed SIM-1 full quaternion and lever-arm transform; GT is posthoc only",
              "gt_sha256": sha(a.gt), "phase_results_sha256": sha(a.phase_results),
              "capture_index_sha256": sha(a.capture_index), "n_events": len(out), "events": out}
    Path(a.output).write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
