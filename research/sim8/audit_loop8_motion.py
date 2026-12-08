#!/usr/bin/env python3
"""Loop8 (no GT) motion-consistency audit for one SIM-8 window run.

For every NDT frame, compares the 0.5 s NDT displacement projected on the
NDT heading against the speed integrated from Kistler and Wheel over the same
window. Reports residuals for the injected window and its controls, plus the
supervisor's actual velocity/LiDAR decisions from events.csv.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim6b"))
import sim6b_common as C

R = 0.30672


def read_kistler(run):
    msgs = C.read_msgs(run / "output", "/sensor/kistler/measurement",
                       "eav25_bsu_msgs/msg/Kistler")
    t = np.array([C.stamp(m.header) for m in msgs])
    # Match the velocity adapter: it fuses velocity_raw, not the resultant.
    v = np.array([m.velocity_raw.x for m in msgs])
    o = np.argsort(t)
    return t[o], v[o]


def read_wheel(run):
    msgs = C.read_msgs(run / "output", "/vehicle/eav26_bsu/wheels_speed",
                       "eav26_bsu_msgs/msg/WheelSpeed")
    t = np.array([C.stamp(m.header) for m in msgs])
    # Match the velocity adapter: rear-wheel mean.
    v = 0.5 * R * np.array([m.rl_rad_s + m.rr_rad_s for m in msgs])
    o = np.argsort(t)
    return t[o], v[o]


def integrate(t_src, v_src, a, b):
    m = (t_src >= a) & (t_src <= b)
    if m.sum() < 2:
        return None
    return float(np.trapz(v_src[m], t_src[m]))


def summarize(x):
    x = np.asarray(x, dtype=float)
    if not x.size:
        return None
    return {"n": int(x.size), "mean": float(x.mean()), "std": float(x.std()),
            "p95_abs": float(np.percentile(abs(x), 95)),
            "max_abs": float(np.max(abs(x)))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args()
    if not (a.run / "COMPLETE").is_file():
        raise SystemExit("run incomplete")
    manifest = json.loads((a.run / "manifest.json").read_text())
    ndt_msgs = C.read_msgs(a.run / "output", "/localization/ndt_pose",
                           "geometry_msgs/msg/PoseWithCovarianceStamped")
    t = np.array([C.stamp(m.header) for m in ndt_msgs])
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y] for m in ndt_msgs])
    q = Rotation.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                             m.pose.pose.orientation.z, m.pose.pose.orientation.w]
                            for m in ndt_msgs])
    o = np.argsort(t)
    t, p, q = t[o], p[o], q[o]
    yaw = q.as_euler("xyz")[:, 2]
    u = np.column_stack([np.cos(yaw), np.sin(yaw)])
    kt, kv = read_kistler(a.run)
    wt, wv = read_wheel(a.run)

    fault = manifest.get("input_fault_manifest")
    origin = float(manifest["first_front_lidar_ns"]) * 1e-9
    fault_span = None
    if fault and fault.get("dvx_mps"):
        fault_span = (origin + fault["fault_start_s"], origin + fault["fault_end_s"])
    span = 0.5
    rows = []
    for i in range(len(t)):
        j = int(np.searchsorted(t, t[i] - span))
        if j >= i or t[i] - t[j] < 0.4:
            continue
        dp = p[i] - p[j]
        dt = t[i] - t[j]
        d_lon = float(np.dot(dp, u[i]))
        ki = integrate(kt, kv, t[j], t[i])
        wi = integrate(wt, wv, t[j], t[i])
        if ki is None or wi is None:
            continue
        rows.append({"t": float(t[i]), "d_lon": d_lon,
                     "kistler_pred": float(ki), "wheel_pred": float(wi),
                     "res_kistler": d_lon - float(ki),
                     "res_wheel": d_lon - float(wi)})
    rt = np.array([r["t"] for r in rows])
    rk = np.array([r["res_kistler"] for r in rows])
    rw = np.array([r["res_wheel"] for r in rows])
    windows = {"all": None}
    if fault_span:
        windows.update(fault=fault_span,
                       pre5=(fault_span[0] - 5., fault_span[0]),
                       post5=(fault_span[1], fault_span[1] + 5.))
    report = {"run": str(a.run), "fault_window_abs_s": fault_span,
              "window_rel_origin_s": {k: None if w is None else
                                      [w[0] - origin, w[1] - origin]
                                      for k, w in windows.items()},
              "windows": {}}
    for name, w in windows.items():
        m = np.ones(rt.size, bool) if w is None else (rt >= w[0]) & (rt < w[1])
        report["windows"][name] = {
            "kistler_residual_m": summarize(rk[m]),
            "wheel_residual_m": summarize(rw[m]),
            "dt_span_s": float(np.median(np.diff(rt))) if rt.size > 1 else None}
    events = list(csv.DictReader((a.run / "events.csv").open()))
    ks = [r for r in events if r["source"] == "KISTLER"]
    reasons = {}
    for r in ks:
        reasons[r["reason"]] = reasons.get(r["reason"], 0) + 1
    in_fault = [r for r in ks if fault_span and
                fault_span[0] <= int(r["event_stamp_ns"]) * 1e-9 < fault_span[1] + 1.0]
    fault_reasons = {}
    for r in in_fault:
        fault_reasons[r["reason"]] = fault_reasons.get(r["reason"], 0) + 1
    lidar = [r for r in events if r["source"] == "LIDAR"]
    lfault = [r for r in lidar if fault_span and
              fault_span[0] <= int(r["event_stamp_ns"]) * 1e-9 < fault_span[1] + 1.0]
    report["supervisor"] = {
        "kistler_reasons_all": reasons, "kistler_reasons_fault_plus1s": fault_reasons,
        "lidar_n": len(lidar), "lidar_accepted": sum(int(r["accepted"]) for r in lidar),
        "lidar_fault_n": len(lfault),
        "lidar_fault_accepted": sum(int(r["accepted"]) for r in lfault),
        "lidar_fault_reasons": {r["reason"]: sum(1 for x in lfault if x["reason"] == r["reason"])
                                for r in lfault},
        "c2_fault": sum(any(k in r["reason"] for k in
                            ("SIM8_CORRECTION", "SIM8_SIGN", "SIM8_LIMIT",
                             "SIM8_RECOVERY")) for r in lfault),
        "velocity_events_fault": sum(1 for r in lfault if "V1" in r.get("revised_decisions", "")),
        "max_lidar_delta_fault": max((np.hypot(float(r["dx"]), float(r["dy"]))
                                      for r in lfault), default=None),
    }
    a.out.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
