#!/usr/bin/env python3
"""Evaluate FA11 native ESKF map-pose transfer at true state Headers."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def qnorm(q):
    q = np.asarray(q, dtype=float)
    return q / np.linalg.norm(q)


def qrot(q):
    x, y, z, w = qnorm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def qyaw(q):
    r = qrot(q)
    return math.atan2(r[1, 0], r[0, 0])


def slerp(a, b, u):
    a, b = qnorm(a), qnorm(b)
    dot = float(np.dot(a, b))
    if dot < 0:
        b, dot = -b, -dot
    if dot > 0.9995:
        return qnorm(a + u * (b-a))
    angle = math.acos(max(-1.0, min(1.0, dot)))
    return (math.sin((1-u)*angle)*a + math.sin(u*angle)*b) / math.sin(angle)


def wrap(angle):
    return (angle + math.pi) % (2*math.pi) - math.pi


def load_gt(path: Path):
    rows = read_csv(path)
    t = np.asarray([int(r["header_ns"]) for r in rows], dtype=np.int64)
    p = np.asarray([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
    q = np.asarray([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError("GT Header timestamps are not strictly increasing")
    return t, p, q


def gt_at(t_ns: int, gt):
    ts, ps, qs = gt
    j = int(np.searchsorted(ts, t_ns, side="left"))
    if j == 0 or j >= len(ts):
        if j == 0 and t_ns == ts[0]:
            return ps[0], qs[0]
        if j == len(ts) and t_ns == ts[-1]:
            return ps[-1], qs[-1]
        raise ValueError(f"state Header {t_ns} lies outside GT interval")
    if ts[j] == t_ns:
        return ps[j], qs[j]
    u = (t_ns-ts[j-1])/(ts[j]-ts[j-1])
    return ps[j-1] + u*(ps[j]-ps[j-1]), slerp(qs[j-1], qs[j], u)


def state_rows(path: Path):
    rows = read_csv(path)
    if not rows:
        raise ValueError(f"empty state trace: {path}")
    time_col = "state_header_ns" if "state_header_ns" in rows[0] else "stamp_ns"
    needed = [time_col, "px", "py", "pz", "qx", "qy", "qz", "qw"]
    if not set(needed).issubset(rows[0]):
        raise ValueError(f"state trace lacks columns: {set(needed)-set(rows[0])}")
    parsed = []
    for r in rows:
        parsed.append({"t": int(r[time_col]), "p_imu": np.array([float(r[k]) for k in ("px", "py", "pz")]),
                       "q_imu": qnorm([float(r[k]) for k in ("qx", "qy", "qz", "qw")]),
                       "raw": r})
    parsed.sort(key=lambda x: x["t"])
    if len({x["t"] for x in parsed}) != len(parsed):
        raise ValueError(f"duplicate physical state Header in {path}")
    return parsed


def interpolate_state(states, t_ns: int):
    ts = [s["t"] for s in states]
    j = int(np.searchsorted(ts, t_ns, side="left"))
    if j < len(ts) and ts[j] == t_ns:
        return states[j]
    if j == 0 or j >= len(ts):
        raise ValueError(f"state trace does not bracket requested Header {t_ns}")
    a, b = states[j-1], states[j]
    u = (t_ns-a["t"])/(b["t"]-a["t"])
    raw = dict(a["raw"])
    for col in ("vx", "vy", "vz", "bgx", "bgy", "bgz", "bax", "bay", "baz"):
        if col in a["raw"] and col in b["raw"] and a["raw"][col] != "" and b["raw"][col] != "":
            raw[col] = str(float(a["raw"][col]) + u*(float(b["raw"][col])-float(a["raw"][col])))
    return {"t": t_ns, "p_imu": a["p_imu"] + u*(b["p_imu"]-a["p_imu"]),
            "q_imu": slerp(a["q_imu"], b["q_imu"], u), "raw": raw,
            "bracket_ns": b["t"]-a["t"]}


def to_base(state, imu_in_base):
    # StateEstimator stores the IMU-origin position and map->IMU orientation.
    # The SIM-1 calibrated imu_in_base rotation is identity; still apply its
    # translation exactly once here, using the actual state attitude.
    q = state["q_imu"]
    return state["p_imu"] - qrot(q) @ imu_in_base, q


def annotate(states, gt, imu_in_base, route_rows, scan_t0):
    route_t = np.asarray([int(r["header_ns"]) for r in route_rows], dtype=np.int64)
    def route_value(row, *names):
        for name in names:
            if name in row and row[name] != "":
                return row[name]
        raise ValueError(f"route index lacks any of {names}")
    route = []
    for s in states:
        pb, qe = to_base(s, imu_in_base)
        pg, qg = gt_at(s["t"], gt)
        err_world = pb-pg
        body = qrot(qg).T @ err_world
        yaw_err = wrap(qyaw(qe)-qyaw(qg))
        i = int(np.searchsorted(route_t, s["t"], side="left"))
        if i == len(route_t): i -= 1
        if i and abs(route_t[i-1]-s["t"]) < abs(route_t[i]-s["t"]): i -= 1
        rr = route_rows[i]
        elapsed = (s["t"]-scan_t0)*1e-9
        phase = ("0_1s" if elapsed < 1 else "1_5s" if elapsed < 5 else
                 "5_10s" if elapsed < 10 else "remaining")
        speed = float(route_value(rr, "speed_mps", "gt_speed_mps"))
        curvature = abs(float(route_value(rr, "curvature_inv_m", "gt_curvature_inv_m")))
        scene = "high_speed_bend" if speed >= 25 and curvature >= .005 else (
            "high_speed_straight" if speed >= 25 else "ordinary_or_stationary")
        route.append({"state_header_ns": s["t"], "elapsed_from_validation_s": elapsed,
            "phase": phase, "scene": scene,
            "segment_50m": int(float(route_value(rr, "arc_m", "arc_s_m"))//50),
            "arc_m": float(route_value(rr, "arc_m", "arc_s_m")),
            "speed_mps": speed, "curvature_inv_m": curvature,
            "err_x_world_m": err_world[0], "err_y_world_m": err_world[1], "err_z_m": err_world[2],
            "err_longitudinal_m": body[0], "err_lateral_m": body[1], "err_vertical_m": body[2],
            "err_xy_m": float(np.linalg.norm(err_world[:2])), "err_yaw_deg": math.degrees(yaw_err),
            "px_base": pb[0], "py_base": pb[1], "pz_base": pb[2],
            "vx": s["raw"].get("vx", ""), "vy": s["raw"].get("vy", ""),
            "bgz": s["raw"].get("bgz", "")})
    return route


def metric(rows):
    if not rows: return {"n": 0}
    out = {"n": len(rows)}
    for name, col in (("xy", "err_xy_m"), ("lateral", "err_lateral_m"),
                      ("longitudinal", "err_longitudinal_m"), ("yaw_deg", "err_yaw_deg")):
        x = np.asarray([float(r[col]) for r in rows])
        out[f"{name}_signed_mean"] = float(np.mean(x))
        out[f"{name}_rmse"] = float(np.sqrt(np.mean(x*x)))
        out[f"{name}_abs_mean"] = float(np.mean(np.abs(x)))
        out[f"{name}_abs_p50"] = float(np.median(np.abs(x)))
        out[f"{name}_abs_p95"] = float(np.percentile(np.abs(x), 95))
        out[f"{name}_abs_p99"] = float(np.percentile(np.abs(x), 99))
        out[f"{name}_abs_max"] = float(np.max(np.abs(x)))
        if name == "xy": out["xy_rmse"] = float(np.sqrt(np.mean(x*x)))
    return out


def summarize(rows):
    groups = {"all": rows}
    for col in ("phase", "scene", "segment_50m"):
        for key in sorted({r[col] for r in rows}):
            groups[f"{col}={key}"] = [r for r in rows if r[col] == key]
    return {name: metric(values) for name, values in groups.items()}


def segment_scene(bend_headers: int, total_headers: int) -> str:
    if total_headers <= 0 or not 0 <= bend_headers <= total_headers:
        raise ValueError("invalid segment coverage counts")
    if bend_headers == total_headers:
        return "high_speed_bend"
    if bend_headers:
        return "mixed_high_speed_bend"
    return "non_high_speed_bend"


def paired_absolute_gain(a, b):
    """Return per-frame paired gain median and difference of arm medians."""
    aa, bb = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    if aa.size == 0 or aa.size != bb.size or not np.isfinite(aa).all() or not np.isfinite(bb).all():
        raise ValueError("paired absolute-error arrays must be nonempty, finite and equal length")
    return float(np.median(aa-bb)), float(np.median(aa)-np.median(bb))


def numbers(cell: str):
    return np.asarray([float(v) for v in cell.split(";") if v != ""], dtype=float)


def lidar_event_analysis(path: Path, outdir: Path, gt, imu_in_base, paired_headers):
    rows = [r for r in read_csv(path) if r["source"] == "LIDAR"]
    if not rows:
        raise ValueError("no LiDAR update rows in native shadow event trace")
    out = []
    for r in rows:
        header_ns = int(r["header_ns"])
        gt_p, gt_q = gt_at(header_ns, gt)
        z = {"event_id": int(r["event_id"]), "header_ns": header_ns,
             "is_fa9_paired_map_observation": int(header_ns in paired_headers),
             "n0_accepted": int(r["n0_accepted"]), "s0_accepted": int(r["s0_accepted"]),
             "n0_reason": r["n0_reason"], "s0_reason": r["s0_reason"],
             "n0_nis": float(r["n0_nis"]), "s0_nis": float(r["s0_nis"])}
        for arm in ("n0", "s0"):
            innov = numbers(r[f"{arm}_innovation"])
            k = numbers(r[f"{arm}_applied_K"])
            if innov.size == 6 and k.size == 90:
                k = k.reshape(15, 6)
                dx_linear = k @ innov
                z[f"{arm}_innovation_position_norm"] = float(np.linalg.norm(innov[:3]))
                z[f"{arm}_innovation_attitude_norm_rad"] = float(np.linalg.norm(innov[3:]))
                z[f"{arm}_K_position_fro"] = float(np.linalg.norm(k[:3, :3]))
                z[f"{arm}_K_attitude_fro"] = float(np.linalg.norm(k[6:9, 3:6]))
            else:
                z[f"{arm}_innovation_position_norm"] = math.nan
                z[f"{arm}_innovation_attitude_norm_rad"] = math.nan
                z[f"{arm}_K_position_fro"] = math.nan
                z[f"{arm}_K_attitude_fro"] = math.nan
                dx_linear = np.full(15, math.nan)
            for state_key in ("scan_prior_state", "scan_posterior_state", "frontier_after"):
                v = numbers(r[f"{arm}_{state_key}"])
                if v.size >= 10:
                    z[f"{arm}_{state_key}_x"] = v[0]
                    z[f"{arm}_{state_key}_y"] = v[1]
                    z[f"{arm}_{state_key}_z"] = v[2]
                    z[f"{arm}_{state_key}_qw"] = v[9]
                else:
                    for axis in "xyz": z[f"{arm}_{state_key}_{axis}"] = math.nan
                    z[f"{arm}_{state_key}_qw"] = math.nan
                if v.size >= 10:
                    state = {"p_imu": v[:3], "q_imu": v[6:10], "raw": {}}
                    p_base, q_base = to_base(state, imu_in_base)
                    body = qrot(gt_q).T @ (p_base-gt_p)
                    stem = f"{arm}_{state_key}"
                    z[f"{stem}_err_xy_m"] = float(np.linalg.norm((p_base-gt_p)[:2]))
                    z[f"{stem}_err_longitudinal_m"] = float(body[0])
                    z[f"{stem}_err_lateral_m"] = float(body[1])
                    z[f"{stem}_err_yaw_deg"] = math.degrees(wrap(qyaw(q_base)-qyaw(gt_q)))
            prior = numbers(r[f"{arm}_scan_prior_state"])
            post = numbers(r[f"{arm}_scan_posterior_state"])
            if prior.size >= 10 and post.size >= 10:
                z[f"{arm}_scan_position_injection_xyz_m"] = ";".join(f"{x:.17g}" for x in post[:3]-prior[:3])
                z[f"{arm}_scan_position_injection_norm_m"] = float(np.linalg.norm(post[:3]-prior[:3]))
                z[f"{arm}_Kinnovation_position_xyz_m"] = ";".join(f"{x:.17g}" for x in dx_linear[:3])
                z[f"{arm}_Kinnovation_vs_injection_residual_m"] = float(np.linalg.norm((post[:3]-prior[:3])-dx_linear[:3]))
                q0, q1 = qnorm(prior[6:10]), qnorm(post[6:10])
                z[f"{arm}_scan_yaw_injection_deg"] = math.degrees(wrap(qyaw(q1)-qyaw(q0)))
            before = numbers(r[f"{arm}_frontier_before"])
            after = numbers(r[f"{arm}_frontier_after"])
            z[f"{arm}_frontier_before_ns"] = int(r[f"{arm}_frontier_before_ns"])
            z[f"{arm}_frontier_after_ns"] = int(r[f"{arm}_frontier_after_ns"])
            if before.size == 10 and after.size >= 3:
                z[f"{arm}_frontier_delta_xyz_m"] = float(np.linalg.norm(after[:3]-before[:3]))
            else:
                z[f"{arm}_frontier_delta_xyz_m"] = math.nan
        out.append(z)
    with (outdir/"lidar_event_transfer.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
    summary = {"rows": len(out), "paired_map_rows": sum(x["is_fa9_paired_map_observation"] for x in out),
        "n0_accept_count": sum(x["n0_accepted"] for x in out),
        "s0_accept_count": sum(x["s0_accepted"] for x in out),
        "event_identity_rows": len(out),
        "mean_position_gain_fro": {arm: float(np.nanmean([x[f"{arm}_K_position_fro"] for x in out])) for arm in ("n0", "s0")},
        "mean_attitude_gain_fro": {arm: float(np.nanmean([x[f"{arm}_K_attitude_fro"] for x in out])) for arm in ("n0", "s0")},
        "median_nis": {arm: float(np.nanmedian([x[f"{arm}_nis"] for x in out])) for arm in ("n0", "s0")},
        "mean_frontier_state_change_m_including_motion": {arm: float(np.nanmean([x[f"{arm}_frontier_delta_xyz_m"] for x in out])) for arm in ("n0", "s0")},
        "median_scan_position_injection_m": {arm: float(np.nanmedian([x[f"{arm}_scan_position_injection_norm_m"] for x in out])) for arm in ("n0", "s0")},
        "median_scan_position_error_abs_before_m": {arm: float(np.nanmedian([x[f"{arm}_scan_prior_state_err_xy_m"] for x in out])) for arm in ("n0", "s0")},
        "median_scan_position_error_abs_after_m": {arm: float(np.nanmedian([x[f"{arm}_scan_posterior_state_err_xy_m"] for x in out])) for arm in ("n0", "s0")}}
    # A compact first-ten table preserves the event-by-event diagnostic while
    # avoiding any selection by observed accuracy.
    with (outdir/"lidar_event_first10.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out[:10])
    return summary


def make_plots(front, common_rows, per_frame, outdir: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # Four matched source classes: Map-A/Map-B NDT and their fixed-observation
    # ESKF results. Their sampling rates differ, so use true Header-relative time.
    fig, ax = plt.subplots(2, 1, figsize=(14, 9), sharex=True)
    ft0 = int(front[0]["header_ns"])
    fx = [(int(r["header_ns"])-ft0)*1e-9 for r in front]
    ax[0].plot(fx, [r["MapA_err_lateral_m"] for r in front], label="NDT Map-A", lw=1)
    ax[0].plot(fx, [r["MapB_err_lateral_m"] for r in front], label="NDT Map-B", lw=1)
    bx = [float(r["elapsed_from_validation_s"]) for r in common_rows]
    ax[0].plot(bx, [r["F1_err_lateral_m"] for r in common_rows], label="ESKF Map-A poses", alpha=.85)
    ax[0].plot(bx, [r["F2_err_lateral_m"] for r in common_rows], label="ESKF Map-B poses", alpha=.85)
    ax[0].set_ylabel("Signed lateral error (m)"); ax[0].grid(True, alpha=.25); ax[0].legend(ncol=2)
    ax[1].plot(fx, [r["MapA_err_xy_m"] for r in front], label="NDT Map-A", lw=1)
    ax[1].plot(fx, [r["MapB_err_xy_m"] for r in front], label="NDT Map-B", lw=1)
    ax[1].plot(bx, [r["F1_err_xy_m"] for r in common_rows], label="ESKF Map-A poses", alpha=.85)
    ax[1].plot(bx, [r["F2_err_xy_m"] for r in common_rows], label="ESKF Map-B poses", alpha=.85)
    ax[1].set_ylabel("XY error (m)"); ax[1].set_xlabel("Seconds from first held-out Scan Header")
    ax[1].grid(True, alpha=.25); ax[1].legend(ncol=2)
    fig.suptitle("FA11: front-end map effect and fixed-observation ESKF transfer")
    fig.tight_layout(); fig.savefig(outdir/"frontend_backend_error_curves.png", dpi=160); plt.close(fig)
    from matplotlib.colors import Normalize
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))
    color_values = [abs(float(r["err_lateral_m"])) for arm in ("F1", "F2") for r in per_frame[arm]
                    if int(front[0]["header_ns"]) <= r["state_header_ns"] <= int(front[-1]["header_ns"])]
    norm = Normalize(vmin=min(color_values), vmax=max(color_values) if max(color_values)>min(color_values) else min(color_values)+1e-12)
    for axis, arm in zip(ax, ("F1", "F2")):
        rows = [r for r in per_frame[arm]
                if int(front[0]["header_ns"]) <= r["state_header_ns"] <= int(front[-1]["header_ns"])]
        sc = axis.scatter([r["px_base"] for r in rows], [r["py_base"] for r in rows],
                          c=[abs(r["err_lateral_m"]) for r in rows], s=6, cmap="magma", norm=norm)
        axis.set_title(f"{arm}: |lateral error| (m)"); axis.set_xlabel("map x (m)")
        axis.set_ylabel("map y (m)"); axis.set_aspect("equal", adjustable="box"); axis.grid(True, alpha=.2)
    cbar = fig.colorbar(sc, ax=ax, label="Absolute lateral error (m)", shrink=.8)
    cbar.set_ticks(np.linspace(norm.vmin, norm.vmax, 6))
    fig.suptitle("FA11 validation track error heatmap")
    fig.subplots_adjust(wspace=.25, right=.88); fig.savefig(outdir/"track_error_heatmap.png", dpi=160); plt.close(fig)
    # Segment figure is generated from the same all-sample 50 m table as the
    # report. Mixed segments remain visible and are labeled by bend coverage.
    segment_rows = read_csv(outdir/"segment_transfer_50m.csv")
    selected = [r for r in segment_rows if float(r["high_speed_bend_coverage_fraction"]) > 0]
    if selected:
        fig, ax = plt.subplots(figsize=(15, 6))
        x = np.arange(len(selected)); width = .38
        ax.bar(x-width/2, [float(r["F1_lateral_abs_p50"]) for r in selected], width, label="Map-A poses")
        ax.bar(x+width/2, [float(r["F2_lateral_abs_p50"]) for r in selected], width, label="Map-B poses")
        labels = [f'{r["segment_50m"]}\n{100*float(r["high_speed_bend_coverage_fraction"]):.0f}%' for r in selected]
        ax.set_xticks(x, labels); ax.set_xlabel("50 m physical arc-length segment\n(label: high-speed-bend sample coverage)")
        ax.set_ylabel("Median |lateral error| (m)"); ax.set_title("High-speed bend and mixed-segment transfer")
        ax.legend(); ax.grid(axis="y", alpha=.25)
        fig.tight_layout(); fig.savefig(outdir/"high_speed_bend_segment_comparison.png", dpi=160); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--route", type=Path, required=True)
    ap.add_argument("--poses", type=Path, required=True)
    ap.add_argument("--f0", type=Path, required=True)
    ap.add_argument("--f1", type=Path, required=True)
    ap.add_argument("--f2", type=Path, required=True)
    ap.add_argument("--f3", type=Path)
    ap.add_argument("--event-matrix", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--imu-in-base", nargs=3, type=float, default=[1.465, -.172, .353])
    a = ap.parse_args()
    gt = load_gt(a.gt); imu = np.asarray(a.imu_in_base, dtype=float)
    route_rows = read_csv(a.route)
    poses = read_csv(a.poses)
    pair_headers = [int(r["header_ns"]) for r in poses]
    if not pair_headers or len(set(pair_headers)) != len(pair_headers):
        raise ValueError("FA9 paired map pose set is empty or has duplicate Headers")
    if pair_headers != sorted(pair_headers):
        raise ValueError("FA9 paired map pose Headers are not strictly ordered")
    t0 = pair_headers[0]
    arms = {"F0": a.f0, "F1": a.f1, "F2": a.f2}
    if a.f3: arms["F3"] = a.f3
    per_frame, summaries = {}, {}
    for arm, path in arms.items():
        rows = annotate(state_rows(path), gt, imu, route_rows, t0)
        per_frame[arm] = rows
        validation = [r for r in rows if t0 <= r["state_header_ns"] <= pair_headers[-1]]
        summaries[arm] = summarize(validation)
    # Direct comparison only at physically common, true state Header times.
    common = sorted(t for t in (set(r["state_header_ns"] for r in per_frame["F1"]) &
                    set(r["state_header_ns"] for r in per_frame["F2"])) if pair_headers[0] <= t <= pair_headers[-1])
    if not common:
        raise ValueError("F1/F2 have no common state Headers")
    maps = {arm: {r["state_header_ns"]: r for r in per_frame[arm]} for arm in ("F1", "F2")}
    common_rows = []
    for t in common:
        x, y = maps["F1"][t], maps["F2"][t]
        z = {"state_header_ns": t, "elapsed_from_validation_s": x["elapsed_from_validation_s"],
             "phase": x["phase"], "scene": x["scene"], "segment_50m": x["segment_50m"],
             "arc_m": x["arc_m"], "speed_mps": x["speed_mps"], "curvature_inv_m": x["curvature_inv_m"]}
        for arm, r in (("F1", x), ("F2", y)):
            for col in ("err_x_world_m", "err_y_world_m", "err_z_m", "err_lateral_m",
                        "err_longitudinal_m", "err_vertical_m", "err_xy_m", "err_yaw_deg"):
                z[f"{arm}_{col}"] = r[col]
        for col in ("err_xy_m", "err_lateral_m", "err_longitudinal_m", "err_yaw_deg"):
            z[f"F1_minus_F2_{col}"] = float(x[col])-float(y[col])
        common_rows.append(z)
    a.out.mkdir(parents=True, exist_ok=True)
    def write_rows(path, rows):
        if not rows: return
        with path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    for arm, rows in per_frame.items(): write_rows(a.out/f"{arm.lower()}_state_errors.csv", rows)
    write_rows(a.out/"f1_f2_common_header_errors.csv", common_rows)
    # Match-level front-end outcomes at precisely the same 785 physical Headers.
    front = []
    if len({int(r["header_ns"]) for r in poses}) != len(poses) or len({int(r["observation_id"]) for r in poses}) != len(poses):
        raise ValueError("paired pose identity contains duplicate Header or observation ID")
    for row in poses:
        t = int(row["header_ns"]); pg, qg = gt_at(t, gt)
        out = {"observation_id": row["observation_id"], "header_ns": t}
        for arm, prefix in (("MapA", "mapa"), ("MapB", "mapb")):
            p = np.asarray([float(row[f"{prefix}_{k}"]) for k in ("x", "y", "z")])
            q = np.asarray([float(row[f"{prefix}_{k}"]) for k in ("qx", "qy", "qz", "qw")])
            e = qrot(qg).T @ (p-pg)
            out[f"{arm}_err_xy_m"] = float(np.linalg.norm((p-pg)[:2]))
            out[f"{arm}_err_longitudinal_m"] = float(e[0])
            out[f"{arm}_err_lateral_m"] = float(e[1])
            out[f"{arm}_err_yaw_deg"] = math.degrees(wrap(qyaw(q)-qyaw(qg)))
        front.append(out)
    if {int(r["header_ns"]) for r in front} != set(pair_headers):
        raise ValueError("front-end evaluation Header set differs from registered map-pose set")
    write_rows(a.out/"frontend_match_errors.csv", front)
    # Route-aligned F3 comparison uses the exact common F1/F2 state Headers;
    # it interpolates only within its own true Header trace and never uses now().
    common_grid = {}
    if a.f3:
        f3_states = state_rows(a.f3)
        f3_grid = []
        for t in common:
            try:
                state = interpolate_state(f3_states, t)
            except ValueError:
                continue
            f3_grid.extend(annotate([state], gt, imu, route_rows, t0))
        common_grid["F3"] = f3_grid
        write_rows(a.out/"f3_on_f1_f2_common_headers.csv", f3_grid)

    # 50 m physical-segment summaries keep adjacent state samples from
    # masquerading as independent road sections.
    segment_rows = []
    for segment in sorted({int(r["segment_50m"]) for r in common_rows}):
        group = [r for r in common_rows if int(r["segment_50m"]) == segment]
        bend_n = sum(r["scene"] == "high_speed_bend" for r in group)
        bend_fraction = bend_n / len(group)
        scene = segment_scene(bend_n, len(group))
        row = {"segment_50m": segment, "n_common_headers": len(group),
               "scene": scene, "high_speed_bend_headers": bend_n,
               "high_speed_bend_coverage_fraction": bend_fraction,
               "arc_m_median": float(np.median([r["arc_m"] for r in group]))}
        for metric_name, col in (("xy", "err_xy_m"), ("lateral", "err_lateral_m"),
                                 ("longitudinal", "err_longitudinal_m"), ("yaw_deg", "err_yaw_deg")):
            aerr = np.abs([float(r[f"F1_{col}"]) for r in group])
            berr = np.abs([float(r[f"F2_{col}"]) for r in group])
            gains = aerr-berr
            row[f"F1_{metric_name}_abs_p50"] = float(np.median(aerr))
            row[f"F2_{metric_name}_abs_p50"] = float(np.median(berr))
            paired_gain, arm_median_difference = paired_absolute_gain(aerr, berr)
            row[f"{metric_name}_median_paired_frame_abs_gain"] = paired_gain
            row[f"{metric_name}_difference_of_arm_abs_medians"] = arm_median_difference
            row[f"{metric_name}_median_abs_gain"] = row[f"{metric_name}_median_paired_frame_abs_gain"]
            row[f"{metric_name}_improved_frames"] = int(np.sum(gains > 0))
            row[f"{metric_name}_improved_ge_5cm_frames"] = int(np.sum(gains >= .05))
            row[f"{metric_name}_worsened_ge_5cm_frames"] = int(np.sum(gains <= -.05))
        segment_rows.append(row)
    write_rows(a.out/"segment_transfer_50m.csv", segment_rows)
    make_plots(front, common_rows, per_frame, a.out)
    front_stats = {"MapA": metric([{"err_xy_m": r["MapA_err_xy_m"], "err_lateral_m": r["MapA_err_lateral_m"],
        "err_longitudinal_m": r["MapA_err_longitudinal_m"], "err_yaw_deg": r["MapA_err_yaw_deg"]} for r in front]),
        "MapB": metric([{"err_xy_m": r["MapB_err_xy_m"], "err_lateral_m": r["MapB_err_lateral_m"],
        "err_longitudinal_m": r["MapB_err_longitudinal_m"], "err_yaw_deg": r["MapB_err_yaw_deg"]} for r in front])}
    # Interpolate each map's discrete NDT trajectory to the exact F1/F2
    # Estimate Headers. This makes frontend/backend transfer ratios use the
    # same physical times and the same error functional.
    def pose_at(header_ns, key):
        j = int(np.searchsorted(np.asarray(pair_headers, dtype=np.int64), header_ns, side="left"))
        if j < len(pair_headers) and pair_headers[j] == header_ns:
            r = poses[j]
            return (np.asarray([float(r[f"{key}_{k}"]) for k in ("x", "y", "z")]),
                    np.asarray([float(r[f"{key}_{k}"]) for k in ("qx", "qy", "qz", "qw")]))
        if j == 0 or j >= len(pair_headers):
            raise ValueError(f"state Header {header_ns} is outside paired NDT interval")
        lo, hi = pair_headers[j-1], pair_headers[j]
        u = (header_ns-lo)/(hi-lo)
        a, b = poses[j-1], poses[j]
        pa = np.asarray([float(a[f"{key}_{k}"]) for k in ("x", "y", "z")])
        pb = np.asarray([float(b[f"{key}_{k}"]) for k in ("x", "y", "z")])
        qa = np.asarray([float(a[f"{key}_{k}"]) for k in ("qx", "qy", "qz", "qw")])
        qb = np.asarray([float(b[f"{key}_{k}"]) for k in ("qx", "qy", "qz", "qw")])
        return pa + u*(pb-pa), slerp(qa, qb, u)
    matched_front = []
    for t in common:
        pg, qg = gt_at(t, gt)
        z = {"state_header_ns": t}
        for arm, key in (("MapA", "mapa"), ("MapB", "mapb")):
            p, q = pose_at(t, key)
            world = p-pg
            body = qrot(qg).T @ world
            z[f"{arm}_err_xy_m"] = float(np.linalg.norm(world[:2]))
            z[f"{arm}_err_lateral_m"] = float(body[1])
            z[f"{arm}_err_longitudinal_m"] = float(body[0])
            z[f"{arm}_err_yaw_deg"] = math.degrees(wrap(qyaw(q)-qyaw(qg)))
        matched_front.append(z)
    write_rows(a.out/"frontend_errors_on_common_state_headers.csv", matched_front)
    # Transfer ratios use exactly the same timestamps for front and back end.
    def rmse(column, rs): return float(np.sqrt(np.mean(np.square([float(r[column]) for r in rs]))))
    fwd_xy, fwd_lat = rmse("MapA_err_xy_m", matched_front)-rmse("MapB_err_xy_m", matched_front), \
                      rmse("MapA_err_lateral_m", matched_front)-rmse("MapB_err_lateral_m", matched_front)
    back_xy = rmse("F1_err_xy_m", common_rows)-rmse("F2_err_xy_m", common_rows)
    back_lat = rmse("F1_err_lateral_m", common_rows)-rmse("F2_err_lateral_m", common_rows)
    if any(t < pair_headers[0] or t > pair_headers[-1] for t in common):
        raise ValueError("common state Header grid escaped the exact paired validation interval")
    result = {"status": "PASS", "validation_header_interval_ns": [pair_headers[0], pair_headers[-1]], "map_pose_headers": len(pair_headers),
        "F1_F2_common_state_headers": len(common), "F1_F2_header_mismatch_count": len(per_frame["F1"])+len(per_frame["F2"])-2*len(common),
        "base_conversion": {"state_origin": "IMU", "imu_in_base_m": imu.tolist(),
                            "extrinsic_rotation_identity": True, "translation_applied_once": True},
        "front_end": front_stats,
        "front_end_on_common_state_headers": {
            "MapA": metric([{"err_xy_m": r["MapA_err_xy_m"], "err_lateral_m": r["MapA_err_lateral_m"],
                "err_longitudinal_m": r["MapA_err_longitudinal_m"], "err_yaw_deg": r["MapA_err_yaw_deg"]} for r in matched_front]),
            "MapB": metric([{"err_xy_m": r["MapB_err_xy_m"], "err_lateral_m": r["MapB_err_lateral_m"],
                "err_longitudinal_m": r["MapB_err_longitudinal_m"], "err_yaw_deg": r["MapB_err_yaw_deg"]} for r in matched_front])},
        "systems_validation_window": summaries,
        "systems_on_common_F1_F2_headers": {
            "F1": summarize([maps["F1"][t] for t in common]),
            "F2": summarize([maps["F2"][t] for t in common]),
            "F3": summarize(common_grid.get("F3", [])) if a.f3 else None},
        "F3_common_F1_F2_header_grid": {"n": len(common_grid.get("F3", [])),
            "expected_n": len(common), "interpolated_in_header_time": True},
        "segment_weighted_transfer": {
            "physical_50m_segments": len(segment_rows),
            "pure_high_speed_bend_segments": sum(r["scene"] == "high_speed_bend" for r in segment_rows),
            "mixed_high_speed_bend_segments": sum(r["scene"] == "mixed_high_speed_bend" for r in segment_rows),
            "high_speed_bend_any_coverage_segments": sum(float(r["high_speed_bend_coverage_fraction"]) > 0 for r in segment_rows),
            "median_segment_paired_frame_lateral_gain_m": float(np.median([r["lateral_median_paired_frame_abs_gain"] for r in segment_rows])) if segment_rows else None,
            "median_segment_lateral_difference_of_arm_medians_m": float(np.median([r["lateral_difference_of_arm_abs_medians"] for r in segment_rows])) if segment_rows else None,
            "median_segment_paired_frame_xy_gain_m": float(np.median([r["xy_median_paired_frame_abs_gain"] for r in segment_rows])) if segment_rows else None,
            "mean_segment_paired_frame_lateral_gain_m": float(np.mean([r["lateral_median_paired_frame_abs_gain"] for r in segment_rows])) if segment_rows else None,
            "pure_bend_lateral_segments_improved": sum(r["scene"] == "high_speed_bend" and r["lateral_median_paired_frame_abs_gain"] > 0 for r in segment_rows),
            "pure_bend_lateral_segments_total": sum(r["scene"] == "high_speed_bend" for r in segment_rows),
            "mixed_bend_lateral_segments_improved": sum(r["scene"] == "mixed_high_speed_bend" and r["lateral_median_paired_frame_abs_gain"] > 0 for r in segment_rows),
            "pure_bend_median_lateral_paired_gain_m": float(np.median([r["lateral_median_paired_frame_abs_gain"] for r in segment_rows if r["scene"] == "high_speed_bend"])) if any(r["scene"] == "high_speed_bend" for r in segment_rows) else None,
            "pure_bend_segments_worsened_ge_2cm": sum(r["scene"] == "high_speed_bend" and r["lateral_median_paired_frame_abs_gain"] <= -.02 for r in segment_rows),
            "pure_bend_segments_worsened_ge_5cm": sum(r["scene"] == "high_speed_bend" and r["lateral_median_paired_frame_abs_gain"] <= -.05 for r in segment_rows),
            "worst_pure_bend_lateral_gain_m": min((r["lateral_median_paired_frame_abs_gain"] for r in segment_rows if r["scene"] == "high_speed_bend"), default=None)},
        "systems_full_replay": {arm: summarize(rows) for arm, rows in per_frame.items()},
        "common_header_systems": {"F1": summarize([maps["F1"][t] for t in common]),
                                  "F2": summarize([maps["F2"][t] for t in common])},
        "descriptive_rmse_transfer_ratio": {"xy_frontend_gain_m": fwd_xy,
            "xy_backend_gain_m": back_xy, "xy_ratio": back_xy/fwd_xy if abs(fwd_xy)>1e-9 else None,
            "lateral_frontend_gain_m": fwd_lat, "lateral_backend_gain_m": back_lat,
            "lateral_ratio": back_lat/fwd_lat if abs(fwd_lat)>1e-9 else None},
        "qualification_notes": ["F1/F2 are a same-process fixed-observation native ESKF pair, not map-dependent closed loop.",
            "F0 is an archived original Map-A run; it is not the same-process intervention control.",
            "F0 uses the archived states.csv stamp_ns field; its legacy state-time contract is not requalified in FA11 and is supplementary only.",
            "Frontend-to-backend RMSE transfer uses Map-A/Map-B NDT poses interpolated to the exact common F1/F2 Estimate Headers.",
            "All state GT queries use the state Header and GT interpolation; ROS now is not used.",
            "Map-B shares simulator GT/extrinsic generation and is not independent physical truth."]}
    if a.event_matrix:
        result["native_lidar_update_chain"] = lidar_event_analysis(
            a.event_matrix, a.out, gt, imu, set(pair_headers))
    (a.out/"summary.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
