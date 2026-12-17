#!/usr/bin/env python3
"""Offline FA13 audit of archived FA12-R3 Map-B traces; never runs ROS."""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "fa11/evaluation"))
from summarize_transfer import (
    load_gt, gt_at, qrot, qyaw, wrap, slerp,
)

LEVER = np.array([1.465, -0.172, 0.353])
GATE = 1796629460668958976
END = 1796629540669686016


def read_csv(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def read_csv_filtered(path, predicate):
    """Stream a large archived trace while retaining only rows needed by this audit."""
    with Path(path).open(newline="") as f:
        return [row for row in csv.DictReader(f) if predicate(row)]


def write_csv(path, rows):
    if rows:
        with Path(path).open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader(); w.writerows(rows)


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a): return {"n": 0}
    return {"n": int(len(a)), "mean": float(a.mean()), "rmse": float(np.sqrt(np.mean(a*a))),
            "p50_abs": float(np.percentile(np.abs(a), 50)),
            "p95_abs": float(np.percentile(np.abs(a), 95)),
            "p99_abs": float(np.percentile(np.abs(a), 99)), "max_abs": float(np.max(np.abs(a)))}


def gt_arc(gt):
    t, p, _ = gt
    ds = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1)
    return t, np.r_[0., np.cumsum(ds)]


def scene_at(t, gt):
    p0, q0 = gt_at(t-100_000_000, gt); p1, q1 = gt_at(t+100_000_000, gt)
    dist = np.linalg.norm((p1-p0)[:2]); speed = dist/.2
    curvature = abs(wrap(qyaw(q1)-qyaw(q0))) / max(dist, 1e-9)
    return speed, curvature, ("high_speed_bend" if speed >= 25 and curvature >= .005 else
                              "high_speed_straight" if speed >= 25 else "other_motion")


def motion_at(t, gt):
    p0,q0=gt_at(t-100_000_000,gt); p1,q1=gt_at(t+100_000_000,gt)
    p,q=gt_at(t,gt); velocity=(p1-p0)/.2; body_v=qrot(q).T@velocity
    accel=(p1-2*p+p0)/(.1*.1); body_a=qrot(q).T@accel
    yaw_rate=wrap(qyaw(gt_at(t+5_000_000,gt)[1])-qyaw(gt_at(t-5_000_000,gt)[1]))/.01
    def curvature(tc):
        pa,qa=gt_at(tc-100_000_000,gt); pb,qb=gt_at(tc+100_000_000,gt)
        return wrap(qyaw(qb)-qyaw(qa))/max(float(np.linalg.norm((pb-pa)[:2])),1e-9)
    curvature_rate=(curvature(t+100_000_000)-curvature(t-100_000_000))/.2
    return {"gt_speed_mps":float(np.linalg.norm(velocity[:2])),"gt_yaw_rate_rad_s":float(yaw_rate),
            "gt_longitudinal_accel_mps2":float(body_a[0]),"gt_lateral_accel_mps2":float(body_a[1]),
            "gt_sideslip_deg":math.degrees(math.atan2(body_v[1],body_v[0])),
            "gt_curvature_rate_abs_per_m_s":abs(float(curvature_rate))}


def interval_summary(times):
    t = np.asarray(times, dtype=np.int64)
    d = np.diff(t) / 1e6
    return {"n": int(len(t)), "duration_s": float((t[-1]-t[0])*1e-9) if len(t)>1 else 0.,
            "rate_hz": float((len(t)-1)/((t[-1]-t[0])*1e-9)) if len(t)>1 else None,
            "dt_ms": {k: float(np.percentile(d, q)) for k, q in (("p50",50),("p95",95),("p99",99))} | {"max": float(d.max())} if len(d) else {}}


def state_error(row, gt):
    t = int(row["header_ns"]); gp, gq = gt_at(t, gt)
    yaw_gt = qyaw(gq)
    yaw = yaw_gt + math.radians(float(row["err_yaw_deg"]))
    d = np.array([float(row["x"])-gp[0], float(row["y"])-gp[1]])
    return {"xy": float(np.linalg.norm(d)),
            "longitudinal": float(d[0]*math.cos(yaw_gt)+d[1]*math.sin(yaw_gt)),
            "lateral": float(-d[0]*math.sin(yaw_gt)+d[1]*math.cos(yaw_gt)),
            "longitudinal_legacy_estimated_yaw": float(d[0]*math.cos(yaw)+d[1]*math.sin(yaw)),
            "lateral_legacy_estimated_yaw": float(-d[0]*math.sin(yaw)+d[1]*math.cos(yaw)),
            "yaw_deg": float(row["err_yaw_deg"])}


def squared_error_balance(before, after):
    """Return signed error changes; positive G is improvement, positive D is growth."""
    g = np.asarray(before, dtype=float) - np.asarray(after, dtype=float)
    d = np.asarray(before[1:], dtype=float) - np.asarray(after[:-1], dtype=float)
    closure = (float(after[-1]) - float(before[0])) if len(before) else math.nan
    residual = closure - (float(np.sum(d)) - float(np.sum(g))) if len(before) else math.nan
    return {"G": g, "D": d, "closure_m2": closure, "closure_residual_m2": residual}


def project_gt_body(delta_xy, gt_yaw):
    """Project world XY into the same physical GT body frame for all estimates."""
    c, s = math.cos(gt_yaw), math.sin(gt_yaw)
    return np.array([c * delta_xy[0] + s * delta_xy[1], -s * delta_xy[0] + c * delta_xy[1]])


def interpolate_yaw_error(t, t0, t1, err0_deg, err1_deg, gt):
    """Interpolate absolute estimated yaw, then compare at the target GT Header."""
    u = (t - t0) / (t1 - t0)
    _, q0 = gt_at(t0, gt); _, q1 = gt_at(t1, gt); _, qt = gt_at(t, gt)
    y0 = qyaw(q0) + math.radians(err0_deg); y1 = qyaw(q1) + math.radians(err1_deg)
    y = y0 + u * wrap(y1 - y0)
    return math.degrees(wrap(y - qyaw(qt)))


def pose_from_seed(row):
    q = np.array([float(row[k]) for k in ("qx", "qy", "qz", "qw")])
    p_imu = np.array([float(row[k]) for k in ("px", "py", "pz")])
    return p_imu - qrot(q) @ LEVER, q


def decode_state(text):
    """Decode the versioned native-shadow state order: p,v,q_xyzw,bg,ba."""
    v = np.asarray([float(x) for x in text.split(";")], dtype=float)
    if v.shape not in ((10,), (16,)) or not np.isfinite(v).all():
        raise ValueError("native shadow state must contain 10 frontier or 16 full-state values")
    bg, ba = (v[10:13], v[13:16]) if len(v) == 16 else (np.zeros(3), np.zeros(3))
    return {"p": v[:3], "v": v[3:6], "q": v[6:10] / np.linalg.norm(v[6:10]),
            "bg": bg, "ba": ba}


def quat_multiply(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return np.array([aw*bx + ax*bw + ay*bz - az*by,
                     aw*by - ax*bz + ay*bw + az*bx,
                     aw*bz + ax*by - ay*bx + az*bw,
                     aw*bw - ax*bx - ay*by - az*bz])


def so3_exp_quat(v):
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.array([v[0]/2, v[1]/2, v[2]/2, 1.0])
    return np.r_[v * (math.sin(angle/2) / angle), math.cos(angle/2)]


def state_pose_error(state, t, gt):
    """Evaluate native IMU-origin state at base_link against same-Header GT."""
    gp, gq = gt_at(int(t), gt)
    R = qrot(state["q"])
    base = state["p"] - R @ LEVER
    d = base[:2] - gp[:2]
    body = project_gt_body(d, qyaw(gq))
    yaw = math.degrees(wrap(qyaw(state["q"]) - qyaw(gq)))
    return {"xy_m": float(np.linalg.norm(d)), "lateral_m": float(body[1]),
            "longitudinal_m": float(body[0]), "yaw_deg": yaw,
            "base_x": float(base[0]), "base_y": float(base[1])}


def match_base_position_error(position, t, gt):
    """Evaluate an NDT match position, already expressed at base_link."""
    gp, gq = gt_at(int(t), gt)
    d = np.asarray(position, dtype=float)[:2] - gp[:2]
    body = project_gt_body(d, qyaw(gq))
    return {"xy_m": float(np.linalg.norm(d)), "lateral_m": float(body[1]),
            "longitudinal_m": float(body[0])}


def _parse_semicolon(text, shape):
    values = np.asarray([float(x) for x in text.split(";")], dtype=float)
    if values.size != int(np.prod(shape)) or not np.isfinite(values).all():
        raise ValueError(f"matrix/vector payload has {values.size} values, expected {shape}")
    return values.reshape(shape)


def _one_step_pose_update(state_text, p_text, h_text, r_text, innovation_text, yaw_std_rad):
    """Frozen-prior one-update response; does not propagate the candidate forward."""
    state = decode_state(state_text)
    P = _parse_semicolon(p_text, (15, 15))
    H = _parse_semicolon(h_text, (6, 15))
    R = _parse_semicolon(r_text, (6, 6)).copy()
    innovation = _parse_semicolon(innovation_text, (6,))
    q = state["q"]
    R_map_body = qrot(q)
    horizontal_yaw_axis_body = R_map_body.T @ np.array([0.0, 0.0, 1.0])
    horizontal_yaw_axis_body /= np.linalg.norm(horizontal_yaw_axis_body)
    # SO(3) residuals live in the prior body's right tangent. Isolate horizontal
    # yaw variance along R^T z; the orthogonal tilt plane retains the 1-degree R.
    tilt_var = float(R[3, 3])
    yaw_var = float(yaw_std_rad * yaw_std_rad)
    axis = horizontal_yaw_axis_body
    R[3:, 3:] = tilt_var * np.eye(3) + (yaw_var - tilt_var) * np.outer(axis, axis)
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T
    nis = float(innovation @ np.linalg.solve(S, innovation))
    dx = K @ innovation
    Rcorr = qrot(so3_exp_quat(dx[6:9]))
    q_after = quat_multiply(q, so3_exp_quat(dx[6:9]))
    q_after /= np.linalg.norm(q_after)
    state_after = {"p": state["p"] + dx[:3], "v": state["v"] + dx[3:6],
                   "q": q_after, "bg": state["bg"] + dx[9:12],
                   "ba": state["ba"] + dx[12:15]}
    I_KH = np.eye(15) - K @ H
    P_after = I_KH @ P @ I_KH.T + K @ R @ K.T
    theta = dx[6:9]
    a = float(np.linalg.norm(theta)); Sx = np.array([[0.,-theta[2],theta[1]],
        [theta[2],0.,-theta[0]],[-theta[1],theta[0],0.]])
    if a < 1e-7:
        Jr = np.eye(3) - 0.5*Sx + Sx@Sx/6.
    else:
        Jr = np.eye(3) - (1-math.cos(a))/(a*a)*Sx + (a-math.sin(a))/(a*a*a)*(Sx@Sx)
    reset = np.eye(15); reset[6:9,6:9] = Jr
    P_after = reset @ P_after @ reset.T
    return state_after, {"nis": nis, "dx": dx, "P": P_after,
                         "yaw_axis_body": horizontal_yaw_axis_body,
                         "K": K, "R": R, "S": S, "Rcorr": Rcorr}


def _component_stats(rows, keys):
    return {key: stats([float(r[key]) for r in rows]) for key in keys}


def audit_frozen_capture(run, gt_path, outdir):
    """Analyze the completed FA13-C capture without replaying or changing filter state."""
    run, outdir = Path(run), Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    gt = load_gt(Path(gt_path)); gtt, arc = gt_arc(gt)
    events = read_csv(run / "event_trace.csv")
    shadow = read_csv(run / "native_shadow.csv.events.csv")
    shadow_by = {(r["source"], r["header_ns"], r["event_id"]): r for r in shadow}
    lidar = [r for r in events if r["source"] == "LIDAR"]
    lidar_metrics, yaw_rows = [], []
    yaw_sigmas = {"B0_1deg": math.pi/180, "B1_0p5deg": .5*math.pi/180,
                  "B2_0p2deg": .2*math.pi/180, "B3_0p1deg": .1*math.pi/180}
    for e in lidar:
        key = (e["source"], e["event_stamp_ns"], e["event_id"])
        s = shadow_by.get(key)
        if s is None:
            raise ValueError(f"missing native-shadow event identity {key}")
        t = int(e["event_stamp_ns"])
        match_position = np.array([float(e[f"m{i}"]) for i in range(3)])
        prior = decode_state(s["n0_scan_prior_state"])
        posterior = decode_state(s["n0_scan_posterior_state"])
        gt_err_match = match_base_position_error(match_position, t, gt)
        gt_err_prior = state_pose_error(prior, t, gt)
        gt_err_post = state_pose_error(posterior, t, gt)
        arc_m = float(np.interp(t, gtt, arc)); seg = int(arc_m // 50)
        speed, curvature, scene = scene_at(t, gt)
        row = {"header_ns": t, "event_id": e["event_id"], "scene": scene,
               "speed_mps": speed, "curvature_inv_m": curvature, "arc_m": arc_m,
               "segment_50m": seg, "accepted": e["accepted"], "reason": e["reason"],
               "replayed_count": e["replayed"], "frontier_before_ns": e["frontier_before_ns"],
               "frontier_after_ns": e["frontier_after_ns"], "frontier_age_ms": e["frontier_age_ms"],
               "match_xy_m": gt_err_match["xy_m"], "match_lateral_m": gt_err_match["lateral_m"],
               "match_longitudinal_m": gt_err_match["longitudinal_m"],
               "match_yaw_deg": math.nan,
               "scan_prior_xy_m": gt_err_prior["xy_m"], "scan_prior_lateral_m": gt_err_prior["lateral_m"],
               "scan_prior_longitudinal_m": gt_err_prior["longitudinal_m"], "scan_prior_yaw_deg": gt_err_prior["yaw_deg"],
               "scan_post_xy_m": gt_err_post["xy_m"], "scan_post_lateral_m": gt_err_post["lateral_m"],
               "scan_post_longitudinal_m": gt_err_post["longitudinal_m"], "scan_post_yaw_deg": gt_err_post["yaw_deg"],
               "scan_update_G_xy_m2": gt_err_prior["xy_m"]**2-gt_err_post["xy_m"]**2,
               "scan_update_G_lateral_m2": gt_err_prior["lateral_m"]**2-gt_err_post["lateral_m"]**2,
               "scan_update_G_longitudinal_m2": gt_err_prior["longitudinal_m"]**2-gt_err_post["longitudinal_m"]**2,
               "scan_update_G_yaw_deg2": gt_err_prior["yaw_deg"]**2-gt_err_post["yaw_deg"]**2,
               "baseline_nis": float(s["n0_nis"]),
               "scan_post_bgz_rad_s": float(posterior["bg"][2]),
               "scan_post_bax_m_s2": float(posterior["ba"][0])}
        p = _parse_semicolon(s["n0_Pprior"], (15,15))
        H = _parse_semicolon(s["n0_H"], (6,15))
        R = _parse_semicolon(s["n0_R"], (6,6))
        innov = _parse_semicolon(s["n0_innovation"], (6,))
        recorded_K = _parse_semicolon(s["n0_raw_K"], (15,6))
        for name, sigma in yaw_sigmas.items():
            alt, detail = _one_step_pose_update(s["n0_scan_prior_state"], s["n0_Pprior"],
                s["n0_H"], s["n0_R"], s["n0_innovation"], sigma)
            err = state_pose_error(alt, t, gt)
            row[f"{name}_xy_m"] = err["xy_m"]
            row[f"{name}_lateral_m"] = err["lateral_m"]
            row[f"{name}_longitudinal_m"] = err["longitudinal_m"]
            row[f"{name}_yaw_deg"] = err["yaw_deg"]
            row[f"{name}_nis"] = detail["nis"]
            row[f"{name}_bgz_rad_s"] = float(alt["bg"][2])
            row[f"{name}_P_yaw_horizontal"] = float(detail["yaw_axis_body"] @ detail["P"][6:9,6:9] @ detail["yaw_axis_body"])
            row[f"{name}_dtheta_body_norm_deg"] = math.degrees(float(np.linalg.norm(detail["dx"][6:9])))
            row[f"{name}_accepted_nis_gate"] = int(detail["nis"] <= 22.457744)
            if name == "B0_1deg":
                row["B0_K_reconstruction_max_abs"] = float(np.max(np.abs(detail["K"]-recorded_K)))
                row["B0_post_reconstruction_position_m"] = float(np.linalg.norm(alt["p"]-posterior["p"]))
                yaw_axis = detail["yaw_axis_body"]
                row["horizontal_yaw_axis_tilt_from_body_z_deg"] = math.degrees(math.acos(np.clip(abs(yaw_axis[2]),0,1)))
            yaw_rows.append({"header_ns": t, "scene": scene, "segment_50m": seg,
                "candidate": name, "nis": detail["nis"], "accepted_nis_gate": int(detail["nis"] <= 22.457744),
                "xy_m": err["xy_m"], "lateral_m": err["lateral_m"],
                "longitudinal_m": err["longitudinal_m"], "yaw_deg": err["yaw_deg"],
                "bgz_rad_s": float(alt["bg"][2]),
                "dtheta_body_norm_deg": math.degrees(float(np.linalg.norm(detail["dx"][6:9]))),
                "horizontal_yaw_variance_marginal": float(detail["yaw_axis_body"] @ detail["P"][6:9,6:9] @ detail["yaw_axis_body"]),
                "horizontal_yaw_axis_tilt_from_body_z_deg": row.get("horizontal_yaw_axis_tilt_from_body_z_deg", "")})
        lidar_metrics.append(row)
    write_csv(outdir / "frozen_lidar_event_metrics.csv", lidar_metrics)
    write_csv(outdir / "yaw_weight_frozen_prior_response.csv", yaw_rows)

    # Full-state frontier effects by source. A differing before/after Header is
    # deliberately marked mixed with propagation; it is not a pure update effect.
    source_rows = []
    source_counts = Counter()
    for e in shadow:
        source = e["source"]
        if source not in ("IMU", "KISTLER", "LIDAR", "WHEEL"):
            continue
        before_t, after_t = int(e["n0_frontier_before_ns"]), int(e["n0_frontier_after_ns"])
        if not e["n0_frontier_before"] or not e["n0_frontier_after"]: continue
        before, after = decode_state(e["n0_frontier_before"]), decode_state(e["n0_frontier_after"])
        eb, ea = state_pose_error(before, before_t, gt), state_pose_error(after, after_t, gt)
        same_t = before_t == after_t
        source_counts[(source, "same_header" if same_t else "time_advance")] += 1
        source_rows.append({"source": source, "event_id": e["event_id"], "header_ns": int(e["header_ns"]),
            "frontier_before_ns": before_t, "frontier_after_ns": after_t,
            "same_frontier_header": int(same_t), "frontier_dt_ms": (after_t-before_t)/1e6,
            "accepted": e["n0_accepted"], "reason": e["n0_reason"],
            "before_xy_m": eb["xy_m"], "after_xy_m": ea["xy_m"],
            "before_lateral_m": eb["lateral_m"], "after_lateral_m": ea["lateral_m"],
            "before_longitudinal_m": eb["longitudinal_m"], "after_longitudinal_m": ea["longitudinal_m"],
            "before_yaw_deg": eb["yaw_deg"], "after_yaw_deg": ea["yaw_deg"],
            "xy_sq_error_change_m2": eb["xy_m"]**2-ea["xy_m"]**2,
            "lateral_sq_error_change_m2": eb["lateral_m"]**2-ea["lateral_m"]**2,
            "longitudinal_sq_error_change_m2": eb["longitudinal_m"]**2-ea["longitudinal_m"]**2,
            "yaw_sq_error_change_deg2": eb["yaw_deg"]**2-ea["yaw_deg"]**2})
    write_csv(outdir / "frontier_event_effects.csv", source_rows)

    groups = {}
    for label, rows in [("all", lidar_metrics)] + [(x, [r for r in lidar_metrics if r["scene"] == x])
                                                    for x in sorted({r["scene"] for r in lidar_metrics})]:
        groups[label] = {"n": len(rows), "metrics": _component_stats(rows,
            ["match_xy_m","match_lateral_m","match_longitudinal_m",
             "scan_prior_xy_m","scan_prior_lateral_m","scan_prior_longitudinal_m","scan_prior_yaw_deg",
             "scan_post_xy_m","scan_post_lateral_m","scan_post_longitudinal_m","scan_post_yaw_deg"])}
    yaw_summary = {}
    for name in yaw_sigmas:
        rr = [x for x in yaw_rows if x["candidate"] == name]
        yaw_summary[name] = {"n": len(rr), "frozen_prior_local_response_only": True,
            "metrics": _component_stats(rr, ["xy_m","lateral_m","longitudinal_m","yaw_deg","nis","bgz_rad_s","horizontal_yaw_variance_marginal","dtheta_body_norm_deg"]),
            "nis_gate_rejects": sum(int(x["accepted_nis_gate"]) == 0 for x in rr),
            "bend_metrics": _component_stats([x for x in rr if x["scene"]=="high_speed_bend"], ["xy_m","lateral_m","yaw_deg"]),
            "segments_222_223_241_242": {str(seg): _component_stats([x for x in rr if x["segment_50m"]==seg], ["xy_m","lateral_m","yaw_deg"]) for seg in (222,223,241,242)}}
    by_source={}
    for source in sorted({r["source"] for r in source_rows}):
        rows=[r for r in source_rows if r["source"]==source]
        same=[r for r in rows if r["same_frontier_header"]]
        by_source[source]={"n":len(rows),"same_header_n":len(same),"time_advance_n":len(rows)-len(same),
            "same_header_xy_sq_error_change":stats([r["xy_sq_error_change_m2"] for r in same]),
            "same_header_lateral_sq_error_change":stats([r["lateral_sq_error_change_m2"] for r in same]),
            "same_header_longitudinal_sq_error_change":stats([r["longitudinal_sq_error_change_m2"] for r in same]),
            "same_header_yaw_sq_error_change":stats([r["yaw_sq_error_change_deg2"] for r in same]),
            "interpretation":"state/frontier effect after event handling; may include delayed replay; differing Headers also include physical propagation"}
    summary={"run":str(run),"gt":str(gt_path),"validation_window_ns":[GATE,END],
        "event_counts":dict(Counter(r["source"] for r in events)),
        "shadow_event_counts":dict(Counter(r["source"] for r in shadow)),
        "lidar_same_header_frontend_backend":groups,
        "lidar_update_G": {key: {"improvement_n":sum(float(r[key])>0 for r in lidar_metrics),
                                     "error_increase_n":sum(float(r[key])<0 for r in lidar_metrics),
                                     "net_error_reduction":float(sum(float(r[key]) for r in lidar_metrics))}
                           for key in ("scan_update_G_xy_m2","scan_update_G_lateral_m2","scan_update_G_longitudinal_m2","scan_update_G_yaw_deg2")},
        "yaw_weight_frozen_prior_response":yaw_summary,
        "horizontal_yaw_axis_tilt_from_body_z_deg":stats([r["horizontal_yaw_axis_tilt_from_body_z_deg"] for r in lidar_metrics]),
        "baseline_reconstruction":{"max_recorded_K_abs_error":max(float(r["B0_K_reconstruction_max_abs"]) for r in lidar_metrics),
            "max_scan_posterior_position_error_m":max(float(r["B0_post_reconstruction_position_m"]) for r in lidar_metrics)},
        "frontier_source_effects":by_source,
        "eligibility":{"runner_status":json.loads((run.parent/"qualification.json").read_text()).get("status"),
            "runner_reason":json.loads((run.parent/"qualification.json").read_text()).get("reason"),
            "trace_coverage":"diagnostic-only; traces are retained despite full-run native sensor-count hard-gate failure"},
        "limits":["Yaw-weight candidates use each B0 scan-time prior and innovation independently; no candidate state/covariance is propagated to the next event.",
                  "Frontier source changes may include event replay; different frontier Headers also include physical motion.",
                  "No chronological-order reference branch was recorded."]}
    (outdir/"frozen_capture_summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    return summary


def lag1_on_adjacent(rows, value_key, group_key=None, group_value=None, time_key="header_ns"):
    """Lag-1 correlation over adjacent physical samples within one continuous group."""
    left=[];right=[]
    for a,b in zip(rows,rows[1:]):
        if int(b[time_key])-int(a[time_key])>250_000_000: continue
        if group_key and (a[group_key]!=group_value or b[group_key]!=group_value): continue
        left.append(float(a[value_key]));right.append(float(b[value_key]))
    if len(left)<3 or np.std(left)==0 or np.std(right)==0:
        return {"adjacent_pairs":len(left),"lag1_correlation":None}
    return {"adjacent_pairs":len(left),"lag1_correlation":float(np.corrcoef(left,right)[0,1])}


def evaluate_trace_interpolation(trace_rows, time_key, target_times, gt):
    """Compare GT linearly/slerp-interpolated from trace Headers with exact-time GT."""
    ts = np.array([int(r[time_key]) for r in trace_rows], dtype=np.int64)
    gtt, arc = gt_arc(gt)
    records = []
    for t in target_times:
        j = int(np.searchsorted(ts, t))
        if j == 0 or j == len(ts) or ts[j] == t:
            continue
        gap = int(ts[j] - ts[j - 1]); u = (t - ts[j - 1]) / gap
        ga, qa = gt_at(int(ts[j - 1]), gt); gb, qb = gt_at(int(ts[j]), gt)
        interp_p = ga + u * (gb - ga); interp_q = slerp(qa, qb, u)
        exact_p, exact_q = gt_at(int(t), gt)
        d = interp_p - exact_p
        body = project_gt_body(d[:2], qyaw(exact_q))
        speed,curvature,scene=scene_at(int(t),gt)
        arc_m=float(np.interp(t,gtt,arc))
        records.append({"header_ns": int(t), "bracket_ms": gap / 1e6,"scene":scene,
                        "speed_mps":speed,"curvature_inv_m":curvature,"segment_50m":int(arc_m//50),
                        "xy_m": float(np.linalg.norm(d[:2])), "lateral_m": float(body[1]),
                        "longitudinal_m": float(body[0]),
                        "yaw_deg": math.degrees(wrap(qyaw(interp_q) - qyaw(exact_q)))})
    return records


def extended_audit(run, matches, states, gt, pair_rows, event_rows, outdir):
    """Correct time/projection issues and evaluate archived high-rate internal states."""
    seed_raw = read_csv_filtered(run / "seed_trace.csv",
                lambda r:GATE - 30_000_000 <= int(r["state_header_ns"]) <= END)
    match_t = np.array([int(r["header_ns"]) for r in matches], dtype=np.int64)
    sparse_t = np.array([int(r["header_ns"]) for r in states], dtype=np.int64)
    seed_t = np.array([int(r["state_header_ns"]) for r in seed_raw], dtype=np.int64)
    if np.any(np.diff(match_t) <= 0) or np.any(np.diff(sparse_t) <= 0) or np.any(np.diff(seed_t) <= 0):
        raise ValueError("match/state/seed physical Headers must be strictly increasing")
    seed_owned, seed_scan = [], []
    for r in seed_raw:
        t = int(r["state_header_ns"]); pb, q = pose_from_seed(r); gp, gq = gt_at(t, gt)
        d = pb - gp; b = project_gt_body(d[:2], qyaw(gq))
        seed_owned.append({"header_ns": t, "xy_m": float(np.linalg.norm(d[:2])),
            "lateral_m": float(b[1]), "longitudinal_m": float(b[0]),
            "yaw_deg": math.degrees(wrap(qyaw(q)-qyaw(gq)))})
    for m in matches:
        t = int(m["header_ns"]); j = int(np.searchsorted(seed_t, t, side="right") - 1)
        if j < 0: continue
        seed = seed_raw[j]; ts = int(seed_t[j]); age = t-ts
        if age > 25_000_000: continue
        pb, q = pose_from_seed(seed); ps, qs = gt_at(ts, gt); pt, qt = gt_at(t, gt)
        err_own = pb-ps; err_scan = pb-pt
        body_own = project_gt_body(err_own[:2], qyaw(qs)); body_scan = project_gt_body(err_scan[:2], qyaw(qt))
        motion = pt-ps
        # This uses future GT and is only a diagnostic isolation of ordinary motion.
        corrected = pb + motion - pt
        body_corrected = project_gt_body(corrected[:2], qyaw(qt))
        yaw_motion = wrap(qyaw(qt)-qyaw(qs))
        seed_scan.append({"scan_header_ns": t, "seed_header_ns": ts, "age_ms": age/1e6,
            "seed_vs_own_gt_xy_m": float(np.linalg.norm(err_own[:2])),
            "seed_vs_own_gt_lateral_m": float(body_own[1]),
            "seed_vs_own_gt_longitudinal_m": float(body_own[0]),
            "seed_vs_own_gt_yaw_deg": math.degrees(wrap(qyaw(q)-qyaw(qs))),
            "gt_motion_xy_m": float(np.linalg.norm(motion[:2])),
            "gt_motion_yaw_deg": math.degrees(yaw_motion),
            "raw_seed_vs_scan_gt_xy_m": float(np.linalg.norm(err_scan[:2])),
            "raw_seed_vs_scan_gt_lateral_m": float(body_scan[1]),
            "raw_seed_vs_scan_gt_longitudinal_m": float(body_scan[0]),
            "raw_seed_vs_scan_gt_yaw_deg": math.degrees(wrap(qyaw(q)-qyaw(qt))),
            "gt_motion_compensated_xy_m": float(np.linalg.norm(corrected[:2])),
            "gt_motion_compensated_lateral_m": float(body_corrected[1]),
            "gt_motion_compensated_yaw_deg": math.degrees(wrap(qyaw(q)+yaw_motion-qyaw(qt)))})
    write_csv(outdir/"seed_time_aligned.csv", seed_scan)
    # High-rate Seed trace is the current internal IMU-origin state; convert to base_link.
    high_pairs=[]; exact_seed_headers=set(seed_t.tolist())
    for m in matches:
        t=int(m["header_ns"]); j=int(np.searchsorted(seed_t,t))
        if j<len(seed_t) and seed_t[j]==t:
            r=seed_raw[j]; pb,q=pose_from_seed(r); gp,gq=gt_at(t,gt); d=pb-gp; b=project_gt_body(d[:2],qyaw(gq))
            high_pairs.append({"header_ns":t,"xy_m":float(np.linalg.norm(d[:2])),"lateral_m":float(b[1]),"longitudinal_m":float(b[0]),"yaw_deg":math.degrees(wrap(qyaw(q)-qyaw(gq)))})
    # Evaluate high-rate state interpolated to each Match Header, using the same rule as sparse trace.
    hi_interp=[]
    for m in matches:
        t=int(m["header_ns"]); j=int(np.searchsorted(seed_t,t))
        if j==0 or j==len(seed_t): continue
        if seed_t[j]==t:
            r=seed_raw[j]; pb,q=pose_from_seed(r); gap=0
        else:
            a0,a1=seed_raw[j-1],seed_raw[j]; gap=int(seed_t[j]-seed_t[j-1]);u=(t-seed_t[j-1])/gap
            p0,q0=pose_from_seed(a0);p1,q1=pose_from_seed(a1);pb=p0+u*(p1-p0);q=slerp(q0,q1,u)
        gp,gq=gt_at(t,gt);d=pb-gp;b=project_gt_body(d[:2],qyaw(gq))
        hi_interp.append({"header_ns":t,"bracket_ms":gap/1e6,"xy_m":float(np.linalg.norm(d[:2])),"lateral_m":float(b[1]),"longitudinal_m":float(b[0]),"yaw_deg":math.degrees(wrap(qyaw(q)-qyaw(gq)))})
    sparse_self=evaluate_trace_interpolation(states,"header_ns",match_t,gt)
    seed_self=evaluate_trace_interpolation(seed_raw,"state_header_ns",match_t,gt)
    write_csv(outdir/"gt_interpolation_self_error.csv", [{"trace":"sparse_state",**r} for r in sparse_self]+[{"trace":"seed_trace",**r} for r in seed_self])
    write_csv(outdir/"seed_state_exact_headers.csv",high_pairs)
    # Correct front/back projection from stored event positions; yaw is absent in frontier trace.
    # Recompute G/D by coordinate on the GT body frame and retain XY squared norm.
    event_axis=[]
    def components(t,x,y):
        _,gq=gt_at(t,gt); d=np.array([x,y])
        return np.array([d@d,*project_gt_body(d,qyaw(gq))**2])
    for r in event_rows:
        tb=int(r["frontier_before_ns"]);ta=int(r["frontier_after_ns"])
        event_axis.append((components(tb,float(r["before_x_error_m"]),float(r["before_y_error_m"])),
                           components(ta,float(r["after_x_error_m"]),float(r["after_y_error_m"]))))
    axis_summary={}
    for idx,name in enumerate(("xy_squared_m2","longitudinal_squared_m2","lateral_squared_m2")):
        before=np.array([a[0][idx] for a in event_axis]);after=np.array([a[1][idx] for a in event_axis]);bal=squared_error_balance(before,after)
        axis_summary[name]={"G_error_reduction_positive_count":int(np.sum(bal["G"]>0)),"G_error_increase_negative_count":int(np.sum(bal["G"]<0)),"G_net_error_reduction_m2":float(np.sum(bal["G"])),"D_error_increase_positive_count":int(np.sum(bal["D"]>0)),"D_improvement_negative_count":int(np.sum(bal["D"]<0)),"D_net_error_increase_m2":float(np.sum(bal["D"])),"endpoint_error_change_m2":bal["closure_m2"],"closure_residual_m2":bal["closure_residual_m2"]}
    en_xy=np.array([[float(r["match_err_x_world_m"]),float(r["match_err_y_world_m"])] for r in pair_rows]);ee_xy=np.array([[float(r["estimate_err_x_world_m"]),float(r["estimate_err_y_world_m"])] for r in pair_rows]);delta_xy=ee_xy-en_xy
    en2=np.sum(en_xy*en_xy,axis=1);ee2=np.sum(ee_xy*ee_xy,axis=1);d2=np.sum(delta_xy*delta_xy,axis=1);cross=2*np.sum(en_xy*delta_xy,axis=1)
    pair_decomp={"xy_vector":{"n":len(en_xy),"ndt_error_rmse_m":float(np.sqrt(np.mean(en2))),"eskf_error_rmse_m":float(np.sqrt(np.mean(ee2))),"delta_rmse_m":float(np.sqrt(np.mean(d2))),"component_correlation_x":float(np.corrcoef(en_xy[:,0],ee_xy[:,0])[0,1]),"component_correlation_y":float(np.corrcoef(en_xy[:,1],ee_xy[:,1])[0,1]),"cross_term_2E_dot_m2":float(np.mean(cross)),"eskf_mean_squared_error_m2":float(np.mean(ee2)),"decomposed_mean_squared_error_m2":float(np.mean(en2+d2+cross)),"closure_residual_m2":float(np.mean(ee2-en2-d2-cross)),"opposing_correction_count":int(np.sum(np.sum(en_xy*delta_xy,axis=1)<0)),"aligned_correction_count":int(np.sum(np.sum(en_xy*delta_xy,axis=1)>0))}}
    for axis,en_key,ee_key in (("lateral_gt_body","match_lateral_error_m","estimate_lateral_error_m"),("longitudinal_gt_body","match_longitudinal_error_m","estimate_longitudinal_error_m")):
        en=np.array([float(r[en_key]) for r in pair_rows]);ee=np.array([float(r[ee_key]) for r in pair_rows]);delta=ee-en
        left=float(np.mean(ee*ee));right=float(np.mean(en*en)+np.mean(delta*delta)+2*np.mean(en*delta))
        pair_decomp[axis]={"n":len(en),"ndt_error_rmse":float(np.sqrt(np.mean(en*en))),"eskf_error_rmse":float(np.sqrt(np.mean(ee*ee))),"delta_rmse":float(np.sqrt(np.mean(delta*delta))),"error_correlation":float(np.corrcoef(en,ee)[0,1]),"mean_delta":float(np.mean(delta)),"cross_term_2E_en_delta":float(2*np.mean(en*delta)),"eskf_mean_square":left,"decomposed_mean_square":right,"closure_residual":left-right,"opposing_correction_count":int(np.sum(en*delta<0)),"aligned_correction_count":int(np.sum(en*delta>0))}
    eyaw=np.array([float(r["yaw_estimate_deg"]) for r in pair_rows]);nyaw=np.array([float(r["yaw_match_deg"]) for r in pair_rows]);dyaw=np.array([wrap(math.radians(e-n)) for e,n in zip(eyaw,nyaw)])*180/math.pi
    pair_decomp["yaw_deg"]={"n":len(eyaw),"ndt_error_rmse":float(np.sqrt(np.mean(nyaw*nyaw))),"eskf_error_rmse":float(np.sqrt(np.mean(eyaw*eyaw))),"delta_rmse":float(np.sqrt(np.mean(dyaw*dyaw))),"error_correlation":float(np.corrcoef(nyaw,eyaw)[0,1]),"mean_delta":float(np.mean(dyaw)),"cross_term_2E_en_delta":float(2*np.mean(nyaw*dyaw)),"eskf_mean_square":float(np.mean(eyaw*eyaw)),"decomposed_mean_square":float(np.mean(nyaw*nyaw)+np.mean(dyaw*dyaw)+2*np.mean(nyaw*dyaw)),"closure_residual":float(np.mean(eyaw*eyaw)-(np.mean(nyaw*nyaw)+np.mean(dyaw*dyaw)+2*np.mean(nyaw*dyaw)))}
    for row in pair_rows: row["lateral_estimate_minus_match_m"]=float(row["estimate_lateral_error_m"])-float(row["match_lateral_error_m"])
    autocorrelation={"all":{"ndt_lateral":lag1_on_adjacent(pair_rows,"match_lateral_error_m"),"eskf_lateral":lag1_on_adjacent(pair_rows,"estimate_lateral_error_m"),"eskf_minus_ndt_lateral":lag1_on_adjacent(pair_rows,"lateral_estimate_minus_match_m")}}
    for scene in ("high_speed_straight","high_speed_bend"):
        autocorrelation[scene]={"ndt_lateral":lag1_on_adjacent(pair_rows,"match_lateral_error_m","scene",scene),"eskf_lateral":lag1_on_adjacent(pair_rows,"estimate_lateral_error_m","scene",scene),"eskf_minus_ndt_lateral":lag1_on_adjacent(pair_rows,"lateral_estimate_minus_match_m","scene",scene)}
    autocorrelation["50m_segments"]={}
    gtt,arc=gt_arc(gt)
    pair_with_segment=[]
    for row in pair_rows:
        q=dict(row);q["segment_50m"]=int(float(np.interp(int(row["header_ns"]),gtt,arc))//50);pair_with_segment.append(q)
    for seg in sorted({r["segment_50m"] for r in pair_with_segment}):
        autocorrelation["50m_segments"][str(seg)]={"ndt_lateral":lag1_on_adjacent(pair_with_segment,"match_lateral_error_m","segment_50m",seg),"eskf_lateral":lag1_on_adjacent(pair_with_segment,"estimate_lateral_error_m","segment_50m",seg),"eskf_minus_ndt_lateral":lag1_on_adjacent(pair_with_segment,"lateral_estimate_minus_match_m","segment_50m",seg)}
    # Interpolation self-error stratification and unique Header accounting.
    interp_strata={}
    for label,rows in (("sparse_state",sparse_self),("seed_trace",seed_self)):
        interp_strata[label]={}
        for scene in sorted({r["scene"] for r in rows}):
            group=[r for r in rows if r["scene"]==scene]
            interp_strata[label][scene]={"n":len(group),"xy_rmse_m":stats([r["xy_m"] for r in group])["rmse"],"lateral_rmse_m":stats([r["lateral_m"] for r in group])["rmse"],"lateral_abs_p95_m":stats([r["lateral_m"] for r in group])["p95_abs"],"lateral_max_abs_m":stats([r["lateral_m"] for r in group])["max_abs"],"yaw_rmse_deg":stats([r["yaw_deg"] for r in group])["rmse"]}
        interp_strata[label]["segments_222_223_241_242"]={str(seg):{"n":sum(r["segment_50m"]==seg for r in rows),"lateral_rmse_m":stats([r["lateral_m"] for r in rows if r["segment_50m"]==seg])["rmse"]} for seg in (222,223,241,242)}
    summary={"seed_alignment":{"n":len(seed_scan),"age_ms":stats([r["age_ms"] for r in seed_scan]),
       "own_header":{"xy":stats([r["seed_vs_own_gt_xy_m"] for r in seed_scan]),"yaw_deg":stats([r["seed_vs_own_gt_yaw_deg"] for r in seed_scan])},
       "gt_motion_xy_m":stats([r["gt_motion_xy_m"] for r in seed_scan]),"gt_motion_yaw_deg":stats([r["gt_motion_yaw_deg"] for r in seed_scan]),
       "raw_scan_header":{"xy":stats([r["raw_seed_vs_scan_gt_xy_m"] for r in seed_scan]),"yaw_deg":stats([r["raw_seed_vs_scan_gt_yaw_deg"] for r in seed_scan])},
       "gt_motion_compensated_diagnostic":{"xy":stats([r["gt_motion_compensated_xy_m"] for r in seed_scan]),"yaw_deg":stats([r["gt_motion_compensated_yaw_deg"] for r in seed_scan])},
       "causal_extrapolation":"not available: seed_trace schema has position/orientation/P but no velocity; nearest seed is not NDT-consumed seed"},
      "header_intersections":{"scan_sparse_state_exact":int(len(set(match_t)&set(sparse_t))),"scan_seed_trace_exact":int(len(set(match_t)&set(seed_t))),
         "high_rate_exact_match_eval":len(high_pairs),"high_rate_interpolated_scan_eval":len(hi_interp)},
      "trace_metrics":{"seed_trace_at_own_header":{"xy":stats([r["xy_m"] for r in seed_owned]),"lateral":stats([r["lateral_m"] for r in seed_owned]),"longitudinal":stats([r["longitudinal_m"] for r in seed_owned]),"yaw_deg":stats([r["yaw_deg"] for r in seed_owned])},
       "seed_trace_exact_common_scan_header":{"xy":stats([r["xy_m"] for r in high_pairs]),"lateral":stats([r["lateral_m"] for r in high_pairs]),"longitudinal":stats([r["longitudinal_m"] for r in high_pairs]),"yaw_deg":stats([r["yaw_deg"] for r in high_pairs])},
       "seed_trace_interpolated_to_scan":{"xy":stats([r["xy_m"] for r in hi_interp]),"lateral":stats([r["lateral_m"] for r in hi_interp]),"longitudinal":stats([r["longitudinal_m"] for r in hi_interp]),"yaw_deg":stats([r["yaw_deg"] for r in hi_interp]),"bracket_ms":stats([r["bracket_ms"] for r in hi_interp])}},
      "interpolation_self_error":{"sparse_gt_on_state_headers_to_scan":{"n":len(sparse_self),"xy":stats([r["xy_m"] for r in sparse_self]),"lateral":stats([r["lateral_m"] for r in sparse_self]),"longitudinal":stats([r["longitudinal_m"] for r in sparse_self]),"yaw_deg":stats([r["yaw_deg"] for r in sparse_self]),"bracket_ms":stats([r["bracket_ms"] for r in sparse_self])},"seed_gt_on_seed_headers_to_scan":{"n":len(seed_self),"xy":stats([r["xy_m"] for r in seed_self]),"lateral":stats([r["lateral_m"] for r in seed_self]),"longitudinal":stats([r["longitudinal_m"] for r in seed_self]),"yaw_deg":stats([r["yaw_deg"] for r in seed_self]),"bracket_ms":stats([r["bracket_ms"] for r in seed_self])}},
      "interpolation_self_error_strata":interp_strata,
      "same_header_error_decomposition_gt_body":pair_decomp,
      "same_header_lateral_lag1_autocorrelation":autocorrelation,
      "frontier_squared_error_balance_by_component":axis_summary,
      "frontier_yaw_error":"unavailable: event_trace records dyaw but no absolute before/after yaw; absolute yaw error G/D cannot be reconstructed"}
    (outdir/"a2_corrections.json").write_text(json.dumps(summary,indent=2)+"\n")
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--archive", type=Path)
    ap.add_argument("--gt", type=Path)
    ap.add_argument("--fa11-segments", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--diagnostic-run", type=Path,
                    help="analyze one frozen current-run capture; does not start ROS or replay")
    a = ap.parse_args()
    if not a.out:
        ap.error("--out is required")
    a.out.mkdir(parents=True, exist_ok=True)
    if a.diagnostic_run:
        if not a.gt:
            ap.error("--gt is required with --diagnostic-run")
        audit_frozen_capture(a.diagnostic_run, a.gt, a.out)
        return
    if not all((a.archive, a.gt, a.fa11_segments, a.out)):
        ap.error("--archive, --gt, --fa11-segments and --out are required for the FA13-A audit")
    run = a.archive / "runs/map_b_diagnostic_v2/replay/run_01"
    result = a.archive / "results/closed_loop_diagnostic_v1"
    gt = load_gt(a.gt); gtt, arc = gt_arc(gt)
    matches = [r for r in read_csv(result/"map_b_match.csv") if GATE <= int(r["header_ns"]) <= END]
    states = [r for r in read_csv(result/"map_b_state.csv") if GATE <= int(r["header_ns"]) <= END]
    st = np.array([int(r["header_ns"]) for r in states], dtype=np.int64)
    mt = np.array([int(r["header_ns"]) for r in matches], dtype=np.int64)
    state_metrics = {}
    state_rows = []
    for r in states:
        t = int(r["header_ns"]); speed=float(r["speed_mps"]); curv=float(r["curvature_inv_m"])
        arc_m=float(np.interp(t, gtt, arc)); seg=int(arc_m//50); e=state_error(r,gt)
        state_rows.append({"header_ns":t,"arc_m":arc_m,"segment_50m":seg,"scene":r["scene"],
                           "speed_mps":speed,"curvature_inv_m":curv,**motion_at(t,gt),**e,
                           "lateral_demeaned_m":e["lateral"]})
    means={k:float(np.mean([r[k] for r in state_rows])) for k in ("lateral","longitudinal","yaw_deg")}
    for r in state_rows:
        for k in means: r[k+"_demeaned"] = r[k]-means[k]
    for label, subset in [("all",state_rows)]+[(s,[r for r in state_rows if r["scene"]==s]) for s in sorted({r["scene"] for r in state_rows})]:
        state_metrics[label]={k:stats([r[k] for r in subset]) for k in ("xy","lateral","longitudinal","yaw_deg","lateral_demeaned","longitudinal_demeaned","yaw_deg_demeaned")}
    # Error persistence on the native 6.6 Hz diagnostic-state time series.
    lat=np.array([r["lateral"] for r in state_rows]);
    state_metrics["all"]["lateral_lag1_autocorrelation"] = float(np.corrcoef(lat[:-1],lat[1:])[0,1])
    state_metrics["all"]["lateral_persistence"] = {"lag_1_samples_s":float(np.median(np.diff(st))*1e-9),
        "lag_1_correlation":state_metrics["all"]["lateral_lag1_autocorrelation"],
        "continuous_runs_abs_lateral_ge_0_10m": max_run(state_rows,lambda r:abs(r["lateral"])>=.10)}
    groups={
      "speed_lt_25mps":lambda r:r["gt_speed_mps"]<25,
      "speed_ge_25mps":lambda r:r["gt_speed_mps"]>=25,
      "curvature_ge_0_005":lambda r:abs(r["curvature_inv_m"])>=.005,
      "curvature_lt_0_005":lambda r:abs(r["curvature_inv_m"])<.005,
      "yaw_rate_abs_lt_0_05":lambda r:abs(r["gt_yaw_rate_rad_s"])<.05,
      "yaw_rate_abs_ge_0_2":lambda r:abs(r["gt_yaw_rate_rad_s"])>=.2,
      "accel_abs_lt_0_5":lambda r:abs(r["gt_longitudinal_accel_mps2"])<.5,
      "accel_abs_ge_1_5":lambda r:abs(r["gt_longitudinal_accel_mps2"])>=1.5,
      "sideslip_abs_lt_1deg":lambda r:abs(r["gt_sideslip_deg"])<1,
      "sideslip_abs_ge_3deg":lambda r:abs(r["gt_sideslip_deg"])>=3,
      "curvature_rate_below_median":lambda r:r["gt_curvature_rate_abs_per_m_s"]<=float(np.median([q["gt_curvature_rate_abs_per_m_s"] for q in state_rows])),
      "curvature_rate_above_median":lambda r:r["gt_curvature_rate_abs_per_m_s"]>float(np.median([q["gt_curvature_rate_abs_per_m_s"] for q in state_rows])),
    }
    state_metrics["motion_groups"]={name:{"n":sum(pred(r) for r in state_rows),
      "lateral":stats([r["lateral"] for r in state_rows if pred(r)]),
      "xy":stats([r["xy"] for r in state_rows if pred(r)]),"yaw_deg":stats([r["yaw_deg"] for r in state_rows if pred(r)])}
      for name,pred in groups.items()}
    seg_rows=[]
    for seg in sorted({r["segment_50m"] for r in state_rows}):
        group=[r for r in state_rows if r["segment_50m"]==seg]
        bend=sum(r["scene"]=="high_speed_bend" for r in group)
        seg_rows.append({"segment_50m":seg,"arc_start_m":seg*50,"n":len(group),"bend_n":bend,
          "bend_coverage":bend/len(group),"lateral_abs_p50_m":float(np.median(np.abs([r["lateral"] for r in group]))),
          "lateral_abs_p95_m":float(np.percentile(np.abs([r["lateral"] for r in group]),95)),
          "lateral_signed_mean_m":float(np.mean([r["lateral"] for r in group])),
          "xy_rmse_m":stats([r["xy"] for r in group])["rmse"],
          "yaw_abs_p95_deg":float(np.percentile(np.abs([r["yaw_deg"] for r in group]),95))})
    write_csv(a.out/"mapb_state_50m.csv",seg_rows); write_csv(a.out/"mapb_state_errors.csv",state_rows)

    # Match-to-estimate comparison uses true Header interpolation, not CSV row pairing.
    pair_rows=[]; match_offsets=[]
    for m in matches:
        t=int(m["header_ns"]); j=int(np.searchsorted(st,t));
        if j==0 or j==len(st): continue
        gap=int(st[j]-st[j-1]); u=(t-st[j-1])/gap
        if gap>250_000_000: continue
        a0,a1=states[j-1],states[j]
        gp,gq=gt_at(t,gt); yaw_gt=qyaw(gq)
        # Interpolate ESKF XY and yaw by physical Header; evaluate in the GT body frame.
        p=np.array([float(a0["x"]),float(a0["y"])])*(1-u)+np.array([float(a1["x"]),float(a1["y"])])*u
        yaw0,yaw1=qyaw(gt_at(int(st[j-1]),gt)[1])+math.radians(float(a0["err_yaw_deg"])),qyaw(gt_at(int(st[j]),gt)[1])+math.radians(float(a1["err_yaw_deg"]))
        yaw=yaw0+u*wrap(yaw1-yaw0)
        yaw_error=math.degrees(wrap(yaw-yaw_gt))
        matchp=np.array([float(m["x"]),float(m["y"])])
        def err(pose):
            d=pose-gp[:2]; return (float(np.linalg.norm(d)),float(d[0]*math.cos(yaw_gt)+d[1]*math.sin(yaw_gt)),float(-d[0]*math.sin(yaw_gt)+d[1]*math.cos(yaw_gt)))
        me=err(matchp); ee=err(p)
        me_legacy=err(matchp) # retained explicit historical projection below
        de_match=matchp-gp[:2]; de_est=p-gp[:2]
        me_legacy=(float(-de_match[0]*math.sin(yaw_gt+math.radians(float(m["err_yaw_deg"])))+de_match[1]*math.cos(yaw_gt+math.radians(float(m["err_yaw_deg"])))))
        ee_legacy=(float(-de_est[0]*math.sin(yaw)+de_est[1]*math.cos(yaw)))
        pair_rows.append({"header_ns":t,"bracket_width_ms":gap/1e6,"interpolation_fraction":u,
          "scene":m["scene"],"match_xy_error_m":me[0],"estimate_xy_error_m":ee[0],"xy_abs_gain_m":me[0]-ee[0],
          "match_err_x_world_m":float(de_match[0]),"match_err_y_world_m":float(de_match[1]),"estimate_err_x_world_m":float(de_est[0]),"estimate_err_y_world_m":float(de_est[1]),
          "match_lateral_error_m":me[2],"estimate_lateral_error_m":ee[2],"lateral_abs_gain_m":abs(me[2])-abs(ee[2]),
          "match_lateral_legacy_estimated_yaw_m":me_legacy,"estimate_lateral_legacy_estimated_yaw_m":ee_legacy,
          "match_longitudinal_error_m":me[1],"estimate_longitudinal_error_m":ee[1],"yaw_match_deg":float(m["err_yaw_deg"]),
          "yaw_estimate_deg":yaw_error,"yaw_estimate_legacy_linear_error_deg":float((1-u)*float(a0["err_yaw_deg"])+u*float(a1["err_yaw_deg"]))})
    write_csv(a.out/"match_state_same_header.csv",pair_rows)
    # A compact diagnostic figure: physical-location tails plus paired
    # same-Header XY/lateral/yaw RMSE. It is derived from saved rows only.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax0, ax1, ax2) = plt.subplots(3, 1, figsize=(11, 9), constrained_layout=True)
    xx=np.array([float(r["segment_50m"])*50+25 for r in seg_rows])
    med=np.array([float(r["lateral_abs_p50_m"]) for r in seg_rows])*100
    p95=np.array([float(r["lateral_abs_p95_m"]) for r in seg_rows])*100
    ax0.fill_between(xx,med,p95,color="#8db3d3",alpha=.35,label="|lateral| P50–P95")
    ax0.plot(xx,med,color="#245b86",lw=1.5,label="|lateral| P50")
    ax0.axhline(10,color="#b24a3a",ls="--",lw=1,label="10 cm")
    ax0.set(xlabel="GT physical arc length (m), 50 m bins",ylabel="Absolute lateral error (cm)",title="Map-B ESKF residual by physical route segment")
    ax0.grid(alpha=.25);ax0.legend(ncol=3,fontsize=8)
    labels=["XY","Lateral"]
    mk=[math.sqrt(np.mean([float(r[k])**2 for r in pair_rows])) for k in ("match_xy_error_m","match_lateral_error_m")]
    ek=[math.sqrt(np.mean([float(r[k])**2 for r in pair_rows])) for k in ("estimate_xy_error_m","estimate_lateral_error_m")]
    x=np.arange(2);w=.36
    ax1.bar(x-w/2,mk,w,label="NDT Match",color="#4e8c66");ax1.bar(x+w/2,ek,w,label="ESKF interpolated",color="#cc8b47")
    ax1.set_xticks(x,labels);ax1.set_ylabel("RMSE (m)");ax1.set_title("Paired 796 NDT Headers; state interpolation bracket ≤201 ms")
    ax1.grid(axis="y",alpha=.25);ax1.legend()
    my=math.sqrt(np.mean([float(r["yaw_match_deg"])**2 for r in pair_rows]))
    ey=math.sqrt(np.mean([float(r["yaw_estimate_deg"])**2 for r in pair_rows]))
    ax2.bar([0],[my],.36,label="NDT Match",color="#4e8c66");ax2.bar([.36],[ey],.36,label="ESKF interpolated",color="#cc8b47")
    ax2.set_xticks([.18],["Yaw"]);ax2.set_ylabel("RMSE (degrees)");ax2.grid(axis="y",alpha=.25);ax2.legend()
    fig.savefig(a.out/"mapb_residual_spatial.png",dpi=160);plt.close(fig)

    # Seed trace is IMU-origin. Convert to base_link with the recorded attitude
    # and pair only causal seeds; enforce a 25 ms maximum seed age.
    seeds=read_csv_filtered(run/"seed_trace.csv",lambda r:GATE-30_000_000<=int(r["state_header_ns"])<=END)
    seed_t=np.array([int(r["state_header_ns"]) for r in seeds],dtype=np.int64); seed_pairs=[]
    for m in matches:
        t=int(m["header_ns"]); j=int(np.searchsorted(seed_t,t,side="right")-1)
        if j<0: continue
        age=t-seed_t[j]
        if age>25_000_000: continue
        s=seeds[j];q=np.array([float(s[k]) for k in ("qx","qy","qz","qw")]);pos=np.array([float(s[k]) for k in ("px","py","pz")])-qrot(q)@LEVER
        gp,gq=gt_at(t,gt); dp=pos-gp; yaw=qyaw(q); yawgt=qyaw(gq)
        seed_pairs.append({"header_ns":t,"seed_header_ns":int(seed_t[j]),"seed_age_ms":age/1e6,
          "seed_xy_error_m":float(np.linalg.norm(dp[:2])),"seed_lateral_error_m":float(-dp[0]*math.sin(yawgt)+dp[1]*math.cos(yawgt)),
          "seed_yaw_error_deg":math.degrees(wrap(yaw-yawgt)),"match_xy_error_m":float(m["err_xy_m"]),
          "match_lateral_error_m":float(m["err_lateral_m"]),"match_yaw_error_deg":float(m["err_yaw_deg"]),"scene":m["scene"]})
    write_csv(a.out/"seed_match_same_scan_header.csv",seed_pairs)

    # Per-LiDAR current frontier update error on a common physical IMU point.
    # This is frontier impact after delayed replay, not scan-time prior/posterior.
    all_events=read_csv_filtered(run/"event_trace.csv",lambda r:GATE<=int(r["event_stamp_ns"])<=END)
    events=[r for r in all_events if r["source"]=="LIDAR"]
    if any(int(b["event_id"]) <= int(c["event_id"]) or int(b["event_stamp_ns"]) <= int(c["event_stamp_ns"]) for c,b in zip(events,events[1:])):
        raise ValueError("LiDAR event trace is not in strict event-id and physical-Header order")
    event_rows=[]
    for event_index, r in enumerate(events):
        tb=int(r["frontier_before_ns"]); ta=int(r["frontier_after_ns"])
        def frontier_err(t,x,y):
            gp,gq=gt_at(t,gt); imu_gt=gp+qrot(gq)@LEVER; d=np.array([float(x),float(y)])-imu_gt[:2]
            return float(d@d),float(d[0]),float(d[1])
        b2,bx,by=frontier_err(tb,r["before_x"],r["before_y"]); a2,ax,ay=frontier_err(ta,r["after_x"],r["after_y"])
        d_prev = b2-float(event_rows[-1]["after_frontier_xy_sq_error_m2"]) if event_rows else None
        event_rows.append({"event_id":r["event_id"],"scan_header_ns":r["event_stamp_ns"],"frontier_before_ns":tb,"frontier_after_ns":ta,
           "frontier_age_ms":float(r["frontier_age_ms"]),"accepted":r["accepted"],"measurement_fused":r["measurement_fused"],
           "replayed":r["replayed"],"nis":r["nis"],"innovation_xyz_norm_m":float(np.linalg.norm([float(r[f"innovation{i}"]) for i in range(3)])),
           "r_position_diag_mean_m2":float(np.mean([float(r[f"R{i}"]) for i in range(3)])),
           "before_frontier_xy_sq_error_m2":b2,"after_frontier_xy_sq_error_m2":a2,"G_frontier_m2":b2-a2,"G_error_reduction_m2":b2-a2,"D_since_previous_lidar_m2":d_prev,"D_error_increase_m2":d_prev,
           "before_x_error_m":bx,"before_y_error_m":by,"after_x_error_m":ax,"after_y_error_m":ay,
           "frontier_time_delta_ms":(ta-tb)/1e6,"revised_decisions":r["revised_decisions"]})
    write_csv(a.out/"lidar_frontier_error_effect.csv",event_rows)
    extended = extended_audit(run, matches, states, gt, pair_rows, event_rows, a.out)
    improvements=[r for r in event_rows if float(r["G_frontier_m2"])>0]; worsened=[r for r in event_rows if float(r["G_frontier_m2"])<0]
    # FA11 was fixed-observation, so compare global-arc 50 m bins only as a
    # location recurrence check; don't conflate its state and this live loop.
    fa11=read_csv(a.fa11_segments); prior_bad=[int(r["segment_50m"]) for r in fa11 if r["scene"]=="high_speed_bend" and float(r["lateral_median_abs_gain"])<=-.05]
    out={"scope":"offline reanalysis of one DIAGNOSTIC_ONLY Map-B run; no replay",
      "window_header_ns":[GATE,END],"window_duration_s":(END-GATE)*1e-9,
      "samples":{"match":interval_summary(mt),"state_trace":interval_summary(st),
        "seed_trace":interval_summary(seed_t),"per_lidar_event":len(events),"event_source_counts":dict(Counter(r["source"] for r in all_events)),
        "state_match_same_header_interpolation":{"n":len(pair_rows),"coverage":len(pair_rows)/len(matches),
          "bracket_width_ms":stats([r["bracket_width_ms"] for r in pair_rows])},
        "seed_match_same_header_causal":{"n":len(seed_pairs),"coverage":len(seed_pairs)/len(matches),"seed_age_ms":stats([r["seed_age_ms"] for r in seed_pairs])}},
      "state_metrics":state_metrics,
      "same_header_match_vs_estimate":{"match_xy":stats([r["match_xy_error_m"] for r in pair_rows]),"estimate_xy":stats([r["estimate_xy_error_m"] for r in pair_rows]),
        "paired_xy_abs_gain":stats([r["xy_abs_gain_m"] for r in pair_rows]),"match_lateral":stats([r["match_lateral_error_m"] for r in pair_rows]),
        "estimate_lateral":stats([r["estimate_lateral_error_m"] for r in pair_rows]),"paired_lateral_abs_gain":stats([r["lateral_abs_gain_m"] for r in pair_rows]),
        "match_yaw":stats([r["yaw_match_deg"] for r in pair_rows]),"estimate_yaw":stats([r["yaw_estimate_deg"] for r in pair_rows])},
      "seed_match":{"seed_xy":stats([r["seed_xy_error_m"] for r in seed_pairs]),"match_xy":stats([r["match_xy_error_m"] for r in seed_pairs]),
        "seed_lateral":stats([r["seed_lateral_error_m"] for r in seed_pairs]),"match_lateral":stats([r["match_lateral_error_m"] for r in seed_pairs]),
        "seed_yaw":stats([r["seed_yaw_error_deg"] for r in seed_pairs]),"match_yaw":stats([r["match_yaw_error_deg"] for r in seed_pairs])},
      "lidar_frontier_effect":{"n":len(event_rows),"G_error_reduction_count":len(improvements),"G_error_increase_count":len(worsened),"G_zero_count":len(event_rows)-len(improvements)-len(worsened),
        "G_sum_m2":float(sum(float(r["G_frontier_m2"]) for r in event_rows)),"G_median_m2":float(np.median([float(r["G_frontier_m2"]) for r in event_rows])),
        "frontier_xy_sq_error_before_m2":stats([r["before_frontier_xy_sq_error_m2"] for r in event_rows]),"frontier_xy_sq_error_after_m2":stats([r["after_frontier_xy_sq_error_m2"] for r in event_rows]),
        "D_inter_lidar":{"n":len(event_rows)-1,"D_error_increase_count":sum(float(r["D_since_previous_lidar_m2"])>0 for r in event_rows[1:]),"D_improvement_count":sum(float(r["D_since_previous_lidar_m2"])<0 for r in event_rows[1:]),"D_net_error_increase_m2":float(sum(float(r["D_since_previous_lidar_m2"]) for r in event_rows[1:])),"median_m2":float(np.median([float(r["D_since_previous_lidar_m2"]) for r in event_rows[1:]]))},
        "lag_ms":stats([r["frontier_age_ms"] for r in event_rows]),"limitations":"G compares delayed-update current frontier before/after; before and after frontier Headers are identical in all 798 rows, but this is not scan-time prior/posterior. D compares successive LiDAR frontiers at successive times and includes IMU propagation plus Kistler/other updates; per-event revisions are not surfaced here. Same IMU reference point from GT lever arm."},
      "fa11_recurrence":{"fa11_pure_bend_50m_segments_worsened_lateral_ge_5cm":prior_bad,
        "fa12r3_same_segment_rows":[r for r in seg_rows if r["segment_50m"] in prior_bad]},
      "a2_corrected_offline_analysis":extended,
      "nis_scope":"full six-dimensional NIS under calibrated base R; not chi-square calibrated for independent observations because closed-loop Seed and Match are correlated; accepted-only selection applies",
      "r_scope":"actual fixed base-pose R: 0.25 m^2 xyz; (1 degree)^2 rad^2 roll/pitch/yaw; PoseWithCovariance input diagonal is provenance/validity only",
      "diagnostic_trace_scope":{"state_trace":"ROS timer requests at >=100 ms and writes only if state Header advanced; output is sparse and may miss ticks","seed_trace":"high-rate Seed publication trace; not a complete serialized IMU event stream","matrices":"FA12-R3 config enabled capture_update_matrices but primary event_trace omits H/P/S/K; native-shadow event file is absent, so matrix capture did not survive in an artifact"}}
    (a.out/"summary.json").write_text(json.dumps(out,indent=2)+"\n")
    print(json.dumps({"samples":out["samples"],"state":state_metrics["all"],"same_header":out["same_header_match_vs_estimate"],"events":out["lidar_frontier_effect"],"prior_bad_segments":prior_bad},indent=2))


def max_run(rows, pred):
    best=cur=0
    for r in rows:
        cur=cur+1 if pred(r) else 0; best=max(best,cur)
    return {"samples":best,"duration_upper_bound_s":best*.2}


if __name__=="__main__": main()
