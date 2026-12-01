#!/usr/bin/env python3
"""Analyze I8-A4 periodic-fusion candidates on selected full-causal windows."""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import numpy as np


MODES = ("A", "F5", "periodic_single", "periodic_far_reference",
         "periodic_bounded", "periodic_bounded_raw_hf_speed")
REPORT_MODES = MODES + ("FAR-LIO Kinematic",)
ORIGINAL_MODE = "Original production EKF"
STATE_FIELDS = (
    "tick_ns", "imu_frontier_ns", "state_age_ns", "base_px", "base_py", "base_pz",
    "base_vx", "base_vy", "base_vz", "omega_x", "omega_y", "omega_z",
    "px", "py", "pz", "vx", "vy", "vz", "qx", "qy", "qz", "qw",
    "bgx", "bgy", "bgz", "bax", "bay", "baz", "accepted_updates", "compute_ns",
)


def pct(values, q):
    values = np.asarray(values, dtype=float)
    return float(np.percentile(values, q)) if values.size else float("nan")


def norm_rows(x):
    return np.linalg.norm(np.asarray(x, dtype=float), axis=1)


def quat_rot(q):
    """Batch rotation matrices for [x,y,z,w] quaternions."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=1)[:, None]
    x, y, z, w = q.T
    r = np.empty((len(q), 3, 3))
    r[:, 0, 0] = 1 - 2 * (y*y + z*z)
    r[:, 0, 1] = 2 * (x*y - z*w)
    r[:, 0, 2] = 2 * (x*z + y*w)
    r[:, 1, 0] = 2 * (x*y + z*w)
    r[:, 1, 1] = 1 - 2 * (x*x + z*z)
    r[:, 1, 2] = 2 * (y*z - x*w)
    r[:, 2, 0] = 2 * (x*z - y*w)
    r[:, 2, 1] = 2 * (y*z + x*w)
    r[:, 2, 2] = 1 - 2 * (x*x + y*y)
    return r


def quat_yaw(q):
    x, y, z, w = np.asarray(q).T
    return np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def far_quaternions(roll, pitch, yaw):
    cr, sr = np.cos(roll/2), np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    cy, sy = np.cos(yaw/2), np.sin(yaw/2)
    return np.column_stack((sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy))


def read_far(path, target_ns, seed_ns):
    with Path(path).open(newline="") as f:
        rows = list(csv.DictReader(f))
    stamp = np.asarray([int(r["stamp_ns"]) for r in rows], dtype=np.int64)
    source_t = (stamp - seed_ns) / 1e9
    target_t = (target_ns - seed_ns) / 1e9
    def field(name): return np.asarray([float(r[name]) for r in rows], dtype=float)
    source_q = far_quaternions(field("roll"), field("pitch"), field("yaw"))
    q_interp = np.empty((len(target_t), 4))
    ix = np.clip(np.searchsorted(source_t, target_t, side="right") - 1,
                 0, len(source_t) - 2)
    alpha = np.clip((target_t-source_t[ix]) /
                    (source_t[ix+1]-source_t[ix]), 0., 1.)[:, None]
    q0, q1 = source_q[ix].copy(), source_q[ix+1].copy()
    q1[np.sum(q0*q1, axis=1) < 0] *= -1
    q_interp = q0*(1-alpha) + q1*alpha
    q_interp /= np.linalg.norm(q_interp, axis=1)[:, None]
    result = np.full((len(target_t), len(STATE_FIELDS)), np.nan)
    result[:, 0] = target_ns
    result[:, 1] = target_ns
    for offset, names in ((3, ("px", "py", "pz")),
                          (6, ("vx", "vy", "vz")),
                          (9, ("wx", "wy", "wz"))):
        for j, name in enumerate(names):
            result[:, offset+j] = np.interp(target_t, source_t, field(name))
    result[:, 12:15] = result[:, 3:6]
    result[:, 15:18] = result[:, 6:9]
    result[:, 18:22] = q_interp
    result[:, 28] = np.interp(target_t, source_t, field("ndt_uses"))
    result[:, 29] = np.interp(target_t, source_t, field("step_us")) * 1000.
    pdiag = np.full((len(target_t), 15), np.nan)
    for j, name in enumerate(("p_xx", "p_yy", "p_zz")):
        pdiag[:, j] = np.interp(target_t, source_t, field(name))
    metadata = {"source_rows": len(rows), "first_stamp_ns": int(stamp[0]),
        "last_stamp_ns": int(stamp[-1]), "status": field("status"),
        "ndt_age_s": field("ndt_age_s"), "ndt_uses": field("ndt_uses"),
        "step_us": field("step_us"), "R_x": field("R_x"), "R_y": field("R_y"),
        "R_z": field("R_z"), "R_yaw": field("R_yaw"), "res_d": field("res_d"),
        "source_t": source_t}
    return result, pdiag, metadata


def read_original_ekf(path, target_ns, seed_ns, bag_start_ns):
    with Path(path).open(newline="") as f:
        rows = list(csv.DictReader(f))
    source_t = np.asarray([float(r["header_time_s"]) for r in rows], dtype=float)
    target_bag_t = (target_ns - bag_start_ns) / 1e9
    result = np.full((len(target_ns), len(STATE_FIELDS)), np.nan)
    result[:, 0] = target_ns
    result[:, 1] = target_ns
    def values(name): return np.asarray([float(r[name]) for r in rows], dtype=float)
    for offset, names in ((3, ("x", "y", "z")), (6, ("vx", "vy"))):
        for j, name in enumerate(names):
            result[:, offset+j] = np.interp(target_bag_t, source_t, values(name))
    result[:, 8] = 0.
    result[:, 9] = 0.; result[:, 10] = 0.
    result[:, 11] = np.interp(target_bag_t, source_t, values("wz"))
    result[:, 12:15] = result[:, 3:6]
    result[:, 15:18] = result[:, 6:9]
    result[:, 18:22] = far_quaternions(np.zeros(len(target_ns)), np.zeros(len(target_ns)),
        np.interp(target_bag_t, source_t, values("yaw")))
    return result, np.full((len(target_ns), 15), np.nan), {
        "source_rows": len(rows), "first_bag_time_s": float(source_t[0]),
        "last_bag_time_s": float(source_t[-1]), "source_t": source_t,
        "step_s": np.diff(source_t)}


def load_states(path):
    rows = defaultdict(list)
    pdiag = defaultdict(list)
    with Path(path).open() as f:
        header = next(f).rstrip("\n").split(",")
        ix = {name: n for n, name in enumerate(header)}
        for line in f:
            if not line.strip():
                continue
            fields = line.rstrip("\n").split(",")
            mode = fields[ix["mode"]]
            rows[mode].append([float(fields[ix[k]]) for k in STATE_FIELDS])
            pdiag[mode].append([float(fields[ix[f"P{n*16}"]]) for n in range(15)])
    return ({m: np.asarray(v, dtype=float) for m, v in rows.items()},
            {m: np.asarray(v, dtype=float) for m, v in pdiag.items()})


def mode_window_metrics(data, covariance, start_s, end_s, seed_ns, reference=None):
    t_all = (data[:, 0] - seed_ns) / 1e9
    keep = (t_all >= start_s) & (t_all < end_s)
    d = data[keep]
    p = covariance[keep]
    if len(d) < 3:
        raise RuntimeError(f"too few samples in {start_s}:{end_s}")
    t = (d[:, 0] - seed_ns) / 1e9
    dt = np.diff(t)
    if np.any(dt <= 0):
        raise RuntimeError("duplicate or reversed output Header in states CSV")
    base_p = d[:, 3:6]
    body_v = d[:, 6:9]
    omega = d[:, 9:12]
    q = d[:, 18:22]
    r = quat_rot(q)
    qmid = q[:-1] + q[1:]
    qmid /= np.linalg.norm(qmid, axis=1)[:, None]
    rmid = quat_rot(qmid)
    delta_map = np.diff(base_p, axis=0)
    delta_mid = np.einsum("nji,nj->ni", rmid, delta_map)
    v0_mid = np.einsum("nji,njk,nk->ni", rmid, r[:-1], body_v[:-1])
    v1_mid = np.einsum("nji,njk,nk->ni", rmid, r[1:], body_v[1:])
    v_mid = .5 * (v0_mid + v1_mid)
    motion_resid = delta_mid - v_mid * dt[:, None]
    yaw = np.unwrap(quat_yaw(q))
    yaw_step = np.diff(yaw)
    wz_mid = .5 * (omega[:-1, 2] + omega[1:, 2])
    yaw_rate_resid = yaw_step - wz_mid * dt
    if reference is None:
        ref_speed = np.linalg.norm(body_v[:, :2], axis=1)
        ref_omega_z = omega[:, 2]
    else:
        ref_speed = np.linalg.norm(reference[:, 6:8], axis=1)
        ref_omega_z = reference[:, 11]
    speed = np.linalg.norm(body_v[:, :2], axis=1)
    speed_mid = .5 * (ref_speed[:-1] + ref_speed[1:])
    turn_rate = np.abs(.5 * (ref_omega_z[:-1] + ref_omega_z[1:]))
    straight_mask = (speed_mid > 10.) & (turn_rate < .03)
    turn_mask = (speed_mid > 10.) & (turn_rate > .08)

    map_v = np.einsum("nij,nj->ni", r, body_v)
    acc = np.diff(map_v, axis=0) / dt[:, None]
    jerk = np.diff(acc, axis=0) / (.5 * (dt[1:] + dt[:-1]))[:, None]
    xy_step = np.linalg.norm(delta_map[:, :2], axis=1)
    lateral = np.abs(delta_mid[:, 1])
    result = {
        "window_start_s": start_s, "window_end_s": end_s, "mode": "",
        "samples": len(d), "duplicate_headers": 0,
        "dt_p50_ms": pct(dt * 1000, 50), "dt_p95_ms": pct(dt * 1000, 95),
        "state_age_p50_ms": pct(d[:, 2] / 1e6, 50),
        "state_age_p95_ms": pct(d[:, 2] / 1e6, 95),
        "state_age_max_ms": pct(d[:, 2] / 1e6, 100),
        "speed_p50_mps": pct(speed, 50), "speed_p95_mps": pct(speed, 95),
        "xy_step_p95_m": pct(xy_step, 95), "xy_step_p99_m": pct(xy_step, 99),
        "xy_step_max_m": pct(xy_step, 100),
        "longitudinal_step_abs_p95_m": pct(np.abs(delta_mid[:, 0]), 95),
        "lateral_step_abs_p95_m": pct(lateral, 95),
        "lateral_step_abs_p99_m": pct(lateral, 99),
        "lateral_step_abs_max_m": pct(lateral, 100),
        "straight_gt10_samples": int(straight_mask.sum()),
        "straight_lateral_step_p95_m": pct(lateral[straight_mask], 95),
        "turn_gt10_samples": int(turn_mask.sum()),
        "turn_lateral_step_p95_m": pct(lateral[turn_mask], 95),
        "position_velocity_resid_norm_p95_m": pct(norm_rows(motion_resid), 95),
        "position_velocity_resid_lateral_p95_m": pct(np.abs(motion_resid[:, 1]), 95),
        "yaw_step_abs_p95_rad": pct(np.abs(yaw_step), 95),
        "yaw_step_abs_max_rad": pct(np.abs(yaw_step), 100),
        "yaw_omega_integral_resid_abs_p95_rad": pct(np.abs(yaw_rate_resid), 95),
        "accel_map_norm_p95_mps2": pct(norm_rows(acc), 95),
        "jerk_map_norm_p95_mps3": pct(norm_rows(jerk), 95),
    }
    names = ("position", "velocity", "attitude", "gyro_bias", "accel_bias")
    for j, name in enumerate(names):
        diag = p[:, 3*j:3*j+3]
        result[f"P_{name}_diag_mean"] = float(np.mean(diag))
        result[f"P_{name}_diag_p95"] = pct(diag.ravel(), 95)
    return result, d, p, t


def vector_field(text, expected=15):
    if not text:
        return None
    x = np.fromstring(text, sep=";")
    return x if len(x) == expected else None


def write_csv(path, rows):
    if not rows:
        return
    with Path(path).open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace", type=Path)
    ap.add_argument("seed", type=Path)
    ap.add_argument("states", type=Path)
    ap.add_argument("diagnostics", type=Path)
    ap.add_argument("outdir", type=Path)
    ap.add_argument("--far-csv", type=Path)
    ap.add_argument("--windows", default=("836:870,888:910,921.214946:941.214946,"
                                           "974:1000,1025:1075,1121.214946:1141.214946"))
    ap.add_argument("--original-ekf-csv", type=Path)
    ap.add_argument("--observation-updates", type=Path,
                    help="exact pre/post Joseph-update trace from the replay runner")
    ap.add_argument("--bag-start-ns", type=int, default=1792252424310191843)
    args = ap.parse_args()
    windows = [tuple(map(float, x.split(":"))) for x in args.windows.split(",")]
    with args.seed.open() as f:
        seed_ns = int(next(csv.DictReader(f))["stamp_ns"])
    args.outdir.mkdir(parents=True, exist_ok=True)
    (args.outdir / "plot_error.txt").unlink(missing_ok=True)
    states, cov = load_states(args.states)
    missing = set(MODES) - set(states)
    if missing:
        raise RuntimeError(f"missing candidate state rows: {sorted(missing)}")

    far_metadata = None
    if args.far_csv:
        all_ticks = np.unique(np.concatenate([
            states["A"][(states["A"][:, 0] - seed_ns >= a * 1e9) &
                        (states["A"][:, 0] - seed_ns < b * 1e9), 0].astype(np.int64)
            for a, b in windows]))
        far_data, far_cov, far_metadata = read_far(args.far_csv, all_ticks, seed_ns)
        states["FAR-LIO Kinematic"] = far_data
        cov["FAR-LIO Kinematic"] = far_cov
    original_metadata = None
    if args.original_ekf_csv:
        original_data, original_cov, original_metadata = read_original_ekf(
            args.original_ekf_csv,
            np.unique(np.concatenate([
                states["A"][(states["A"][:, 0] - seed_ns >= a * 1e9) &
                            (states["A"][:, 0] - seed_ns < b * 1e9), 0].astype(np.int64)
                for a, b in windows])), seed_ns, args.bag_start_ns)
        states[ORIGINAL_MODE] = original_data
        cov[ORIGINAL_MODE] = original_cov
    def original_covers(start_s, end_s):
        if not original_metadata:
            return False
        seed_bag_time = (seed_ns - args.bag_start_ns) / 1e9
        bag_begin, bag_end = start_s + seed_bag_time, end_s + seed_bag_time
        source_t = original_metadata["source_t"]
        within = source_t[(source_t >= bag_begin - .02) & (source_t <= bag_end + .02)]
        return bool(len(within) > 1 and within[0] <= bag_begin + .02 and
                    within[-1] >= bag_end - .02 and np.max(np.diff(within)) <= .05)
    window_metrics = []
    window_data = {}
    for wi, (start, end) in enumerate(windows):
        by_mode = {}
        A = None
        A_data = states["A"][(states["A"][:, 0] - seed_ns >= start * 1e9) &
                              (states["A"][:, 0] - seed_ns < end * 1e9)]
        report_modes = list(REPORT_MODES if args.far_csv else MODES)
        if original_covers(start, end):
            report_modes.append(ORIGINAL_MODE)
        for mode in report_modes:
            m, d, p, t = mode_window_metrics(states[mode], cov[mode], start, end,
                                               seed_ns, A_data)
            m["mode"] = mode
            if A is not None:
                if len(d) != len(A["d"]) or not np.array_equal(d[:, 0], A["d"][:, 0]):
                    raise RuntimeError(f"100Hz slot mismatch in {mode} window {start}:{end}")
                pos_diff = norm_rows(d[:, 3:6] - A["d"][:, 3:6])
                xy_diff = norm_rows(d[:, 3:5] - A["d"][:, 3:5])
                vel_diff = norm_rows(d[:, 6:9] - A["d"][:, 6:9])
                qA, qB = A["d"][:, 18:22], d[:, 18:22]
                dot = np.clip(np.abs(np.sum(qA*qB, axis=1) /
                                     (np.linalg.norm(qA, axis=1)*np.linalg.norm(qB, axis=1))), 0., 1.)
                m["position_offset_vs_A_p50_m"] = pct(pos_diff, 50)
                m["position_offset_vs_A_p95_m"] = pct(pos_diff, 95)
                m["position_offset_vs_A_max_m"] = pct(pos_diff, 100)
                m["xy_offset_vs_A_p50_m"] = pct(xy_diff, 50)
                m["xy_offset_vs_A_p95_m"] = pct(xy_diff, 95)
                m["xy_offset_vs_A_max_m"] = pct(xy_diff, 100)
                m["velocity_offset_vs_A_p95_mps"] = pct(vel_diff, 95)
                m["attitude_offset_vs_A_p95_rad"] = pct(2*np.arccos(dot), 95)
                pdelta = p - A["p"]
                m["P_diagonal_abs_offset_vs_A_p95"] = pct(np.abs(pdelta).ravel(), 95)
            else:
                A = {"d": d, "p": p}
                m["position_offset_vs_A_p50_m"] = 0.
                m["position_offset_vs_A_p95_m"] = 0.
                m["position_offset_vs_A_max_m"] = 0.
                m["xy_offset_vs_A_p50_m"] = 0.
                m["xy_offset_vs_A_p95_m"] = 0.
                m["xy_offset_vs_A_max_m"] = 0.
                m["velocity_offset_vs_A_p95_mps"] = 0.
                m["attitude_offset_vs_A_p95_rad"] = 0.
                m["P_diagonal_abs_offset_vs_A_p95"] = 0.
            by_mode[mode] = (d, p, t)
            window_metrics.append(m)
        window_data[wi] = by_mode
    write_csv(args.outdir / "metrics_windows.csv", window_metrics)

    # Input freshness and real Kistler vx/vy coverage from the original event stream.
    input_rows = []
    with args.trace.open(newline="") as f:
        for widx, (start, end) in enumerate(windows):
            totals = defaultdict(lambda: {"events": 0, "accepted": 0, "fused": 0,
                "ages_ms": [], "vx": [], "vy": [], "use_x": 0, "use_y": 0})
            f.seek(0)
            reader = csv.DictReader(f)
            for r in reader:
                rel = (int(r["event_stamp_ns"]) - seed_ns) / 1e9
                if not (start <= rel < end):
                    continue
                src = r["source"]
                q = totals[src]
                q["events"] += 1
                q["accepted"] += r["accepted"] == "1"
                q["fused"] += r["fused"] == "1"
                q["ages_ms"].append((int(r["frontier_after_ns"]) -
                                     int(r["event_stamp_ns"])) / 1e6)
                if src == "KISTLER":
                    if float(r["payload3"]) > .5:
                        q["vx"].append(float(r["payload0"]))
                        q["vy"].append(float(r["payload1"]))
                    q["use_x"] += float(r["payload4"]) > .5
                    q["use_y"] += float(r["payload5"]) > .5
            for src, q in totals.items():
                input_rows.append({"window_start_s": start, "window_end_s": end,
                    "source": src, "events": q["events"], "accepted": q["accepted"],
                    "fused": q["fused"], "header_age_p50_ms": pct(q["ages_ms"], 50),
                    "header_age_p95_ms": pct(q["ages_ms"], 95),
                    "kistler_vx_p50_mps": pct(q["vx"], 50),
                    "kistler_vx_p95_abs_mps": pct(np.abs(q["vx"]), 95),
                    "kistler_vy_p50_mps": pct(q["vy"], 50),
                    "kistler_vy_p95_abs_mps": pct(np.abs(q["vy"]), 95),
                    "use_x_samples": q["use_x"], "use_y_samples": q["use_y"]})
    write_csv(args.outdir / "input_window_summary.csv", input_rows)

    # Update coupling, reuse and raw-Header velocity refusal audit.
    group = defaultdict(lambda: {"corr": [], "pdelta": [], "nis": [], "raw_nis": [],
        "rdiag": [], "gate_rdiag": [], "accepted": 0, "attempted": 0})
    delay_headers = defaultdict(lambda: defaultdict(list))
    correction_curves = defaultdict(list)
    refusal_rows = []
    refusal_counts = defaultdict(int)
    refusal_runs = defaultdict(lambda: {"current": 0, "first": None, "last": None,
                                         "max_count": 0, "max_duration_ms": 0.})
    periodic_rows = []
    reason_counts = defaultdict(int)
    with args.diagnostics.open(newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            mode = r["mode"]
            kind = r["kind"]
            channel = r["channel"]
            physical = int(r["physical_header_ns"] or 0)
            virtual = int(r["virtual_header_ns"] or 0)
            rel = (virtual if virtual else physical) - seed_ns
            rel /= 1e9
            wi = next((i for i, (a, b) in enumerate(windows) if
                       a <= rel < b), None)
            p_rel = (physical - seed_ns) / 1e9 if physical else rel
            wi_p = next((i for i, (a, b) in enumerate(windows) if
                         a <= p_rel < b), None)
            selected_wi = wi if wi is not None else wi_p
            if selected_wi is None:
                continue
            reason = r["reason"]
            if kind in ("virtual", "share", "physical"):
                key = (windows[selected_wi][0], windows[selected_wi][1], mode, channel)
                g = group[key]
                g["attempted"] += 1
                g["accepted"] += r["update_accepted"] == "1"
                corr = vector_field(r["correction_15"])
                pb = vector_field(r["Pdiag_before_15"])
                pa = vector_field(r["Pdiag_after_15"])
                if corr is not None:
                    g["corr"].append(corr)
                    if channel == "LIDAR" and r["update_accepted"] == "1":
                        correction_curves[(mode, selected_wi)].append(
                            ((virtual - seed_ns) / 1e9, float(np.linalg.norm(corr[:3]))))
                if pb is not None and pa is not None:
                    g["pdelta"].append(pa - pb)
                try:
                    nis, raw_nis = float(r["nis"]), float(r["raw_nis"])
                    if math.isfinite(nis): g["nis"].append(nis)
                    if math.isfinite(raw_nis): g["raw_nis"].append(raw_nis)
                except ValueError:
                    pass
                for field, target in (("R_update", "rdiag"), ("R_gate", "gate_rdiag")):
                    mat = vector_field(r[field], expected=36)
                    if mat is not None:
                        g[target].append(mat.reshape(6, 6).diagonal())
                if channel in ("LIDAR", "KISTLER_VX", "KISTLER_VY", "WHEEL_VX") and \
                        r["update_accepted"] == "1" and physical:
                    delay_headers[(windows[selected_wi][0], windows[selected_wi][1], mode,
                                   channel)][physical].append(virtual)
                if kind == "virtual":
                    periodic_rows.append({"window_start_s": windows[selected_wi][0],
                        "window_end_s": windows[selected_wi][1], "mode": mode,
                        "channel": channel, "physical_header_ns": physical,
                        "virtual_header_ns": virtual, "physical_uses": r["physical_uses"],
                        "nominal_precision_used": r["nominal_precision_used"],
                        "accepted": r["update_accepted"], "nis": r["nis"],
                        "raw_nis": r["raw_nis"], "reason": reason})
            if kind == "input" and mode in ("F5", "periodic_bounded_raw_hf_speed") \
                    and channel in ("KISTLER", "WHEEL"):
                accepted = r["accepted"] == "1"
                reason_counts[(windows[selected_wi][0], windows[selected_wi][1],
                               mode, channel, reason)] += 1
                key = (windows[selected_wi][0], windows[selected_wi][1], mode, channel)
                run = refusal_runs[key]
                if not accepted:
                    refusal_counts[key] += 1
                    row = {"window_start_s": windows[selected_wi][0],
                        "window_end_s": windows[selected_wi][1], "mode": mode,
                        "channel": channel, "event_id": r["event_id"],
                        "physical_header_ns": physical, "relative_header_s": p_rel,
                        "reason": reason}
                    refusal_rows.append(row)
                    run["current"] += 1
                    if run["current"] == 1: run["first"] = p_rel
                    run["last"] = p_rel
                    duration_ms = (run["last"] - run["first"]) * 1000
                    if run["current"] > run["max_count"]:
                        run["max_count"] = run["current"]
                        run["max_duration_ms"] = duration_ms
                else:
                    run["current"] = 0
                    run["first"] = run["last"] = None
    write_csv(args.outdir / "raw_header_velocity_refusals.csv", refusal_rows)
    refusal_hist = defaultdict(int)
    for r in refusal_rows:
        second = math.floor(float(r["relative_header_s"]))
        refusal_hist[(r["window_start_s"], r["window_end_s"], r["mode"],
                      r["channel"], second, r["reason"])] += 1
    with (args.outdir / "raw_header_refusal_histogram.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["window_start_s", "window_end_s", "mode", "channel",
                    "relative_second", "reason", "count"])
        for key, value in sorted(refusal_hist.items()):
            w.writerow([*key, value])

    coupling_rows = []
    for (start, end, mode, channel), g in group.items():
        corr = np.asarray(g["corr"], dtype=float) if g["corr"] else np.empty((0, 15))
        pd = np.asarray(g["pdelta"], dtype=float) if g["pdelta"] else np.empty((0, 15))
        def cstat(a, sl):
            return pct(norm_rows(a[:, sl]), 95) if len(a) else float("nan")
        row = {"window_start_s": start, "window_end_s": end, "mode": mode,
            "channel": channel, "attempted": g["attempted"], "accepted": g["accepted"],
            "correction_position_norm_p95_m": cstat(corr, slice(0, 3)),
            "correction_velocity_norm_p95_mps": cstat(corr, slice(3, 6)),
            "correction_attitude_norm_p95_rad": cstat(corr, slice(6, 9)),
            "correction_gyro_bias_norm_p95_radps": cstat(corr, slice(9, 12)),
            "correction_accel_bias_norm_p95_mps2": cstat(corr, slice(12, 15)),
            "Pdiag_position_delta_mean": float(np.mean(pd[:, :3])) if len(pd) else float("nan"),
            "Pdiag_velocity_delta_mean": float(np.mean(pd[:, 3:6])) if len(pd) else float("nan"),
            "Pdiag_attitude_delta_mean": float(np.mean(pd[:, 6:9])) if len(pd) else float("nan"),
            "Pdiag_gyro_bias_delta_mean": float(np.mean(pd[:, 9:12])) if len(pd) else float("nan"),
            "Pdiag_accel_bias_delta_mean": float(np.mean(pd[:, 12:15])) if len(pd) else float("nan"),
            "NIS_p95": pct(g["nis"], 95), "raw_NIS_p95": pct(g["raw_nis"], 95),
            "R_update_diag_mean": float(np.mean(g["rdiag"])) if g["rdiag"] else float("nan"),
            "R_gate_diag_mean": float(np.mean(g["gate_rdiag"])) if g["gate_rdiag"] else float("nan")}
        coupling_rows.append(row)
    for row in coupling_rows:
        for old, new in (("correction_position_norm_p95_m", "frontier_delta_position_norm_p95_m"),
                         ("correction_velocity_norm_p95_mps", "frontier_delta_velocity_norm_p95_mps"),
                         ("correction_attitude_norm_p95_rad", "frontier_delta_attitude_norm_p95_rad"),
                         ("correction_gyro_bias_norm_p95_radps", "frontier_delta_gyro_bias_norm_p95_radps"),
                         ("correction_accel_bias_norm_p95_mps2", "frontier_delta_accel_bias_norm_p95_mps2")):
            row[new] = row.pop(old)
        row["quantity_scope"] = "current_frontier_before_vs_after_submit_includes_delayed_replay"
    write_csv(args.outdir / "frontier_effects.csv", coupling_rows)

    if args.observation_updates:
        update_groups = defaultdict(list)
        with args.observation_updates.open(newline="") as f:
            for r in csv.DictReader(f):
                rel = (int(r["header_ns"]) - seed_ns) / 1e9
                wi = next((i for i, (a, b) in enumerate(windows) if a <= rel < b), None)
                if wi is not None:
                    update_groups[(windows[wi][0], windows[wi][1], "A", r["channel"])].append(r)

        def csv_matrix(value, rows, cols):
            vals = np.fromstring(value or "", sep=";")
            if vals.size != rows * cols:
                return None
            return vals.reshape(rows, cols)

        pure_rows = []
        for (start, end, mode, channel), records in sorted(update_groups.items()):
            valid = [r for r in records if r["update_available"] == "1"]
            accepted = [r for r in valid if r["update_accepted"] == "1"]
            def vals(rows, field):
                return np.asarray([float(r[field]) for r in rows], dtype=float)
            row = {"window_start_s": start, "window_end_s": end, "mode": mode,
                "channel": channel, "attempted": len(records), "linearized": len(valid),
                "accepted": len(accepted), "accepted_hz": len(accepted) / (end-start),
                "frontier_age_p50_ms": pct(vals(records, "frontier_age_ms"), 50),
                "frontier_age_p95_ms": pct(vals(records, "frontier_age_ms"), 95),
                "replayed_snapshots_p50": pct(vals(records, "replayed"), 50),
                "replayed_snapshots_p95": pct(vals(records, "replayed"), 95)}
            for field in ("dp_base_body_forward", "dp_base_body_lateral"):
                values = vals(accepted, field) if accepted else np.array([], dtype=float)
                row[f"{field}_signed_sum_per_s"] = float(np.sum(values)) / (end-start)
                row[f"{field}_abs_sum_per_s"] = float(np.sum(np.abs(values))) / (end-start)
            for field in ("dp_base_body_forward", "dp_base_body_lateral", "dp_base_body_z",
                          "dp_imu_map_x", "dp_imu_map_y", "dp_imu_map_z", "dv_map_x",
                          "dv_map_y", "dv_map_z", "dtheta_right_x", "dtheta_right_y",
                          "dtheta_right_z", "dbg_x", "dbg_y", "dbg_z", "dba_x", "dba_y", "dba_z"):
                data = vals(accepted, field) if accepted else np.array([], dtype=float)
                if "dp_base_body" in field:
                    for q in (50, 95, 99, 100):
                        row[f"{field}_signed_p{q}"] = pct(data, q)
                        row[f"{field}_abs_p{q}"] = pct(np.abs(data), q)
                else:
                    for q in (50, 95, 99, 100):
                        row[f"{field}_p{q}"] = pct(data, q)
            for block, sl in (("position", slice(0,3)), ("velocity", slice(3,6)),
                              ("attitude", slice(6,9)), ("gyro_bias", slice(9,12)),
                              ("accel_bias", slice(12,15))):
                norms = []
                for r in accepted:
                    if block == "position":
                        d = [float(r[f"dp_imu_map_{axis}"]) for axis in "xyz"]
                    elif block == "velocity":
                        d = [float(r[f"dv_map_{axis}"]) for axis in "xyz"]
                    elif block == "attitude":
                        d = [float(r[f"dtheta_right_{axis}"]) for axis in "xyz"]
                    elif block == "gyro_bias":
                        d = [float(r[f"dbg_{axis}"]) for axis in "xyz"]
                    else:
                        d = [float(r[f"dba_{axis}"]) for axis in "xyz"]
                    norms.append(np.linalg.norm(d))
                for q in (50, 95, 99, 100):
                    row[f"delta_{block}_norm_p{q}"] = pct(norms, q)
            gains, ppv, ppth, ppbg = [], [], [], []
            nis = []
            for r in accepted:
                p = csv_matrix(r["P_before_225"], 15, 15)
                n = int(round(math.sqrt(len(np.fromstring(r["R_update"], sep=";")))))
                h = csv_matrix(r["H"], n, 15) if n else None
                s = csv_matrix(r["S"], n, n) if n else None
                if p is not None:
                    ppv.append(np.linalg.norm(p[0:3, 3:6], ord="fro"))
                    ppth.append(np.linalg.norm(p[0:3, 6:9], ord="fro"))
                    ppbg.append(np.linalg.norm(p[0:3, 9:12], ord="fro"))
                if p is not None and h is not None and s is not None:
                    gains.append(np.linalg.solve(s, h @ p).T)
                ni = float(r["nis"])
                if math.isfinite(ni): nis.append(ni)
            for name, data in (("Ppv_fro", ppv), ("Pp_theta_fro", ppth), ("Pp_bg_fro", ppbg)):
                row[name + "_p50"] = pct(data, 50)
                row[name + "_p95"] = pct(data, 95)
            for block, sl in (("K_position", slice(0,3)), ("K_velocity", slice(3,6)),
                              ("K_attitude", slice(6,9)), ("K_gyro_bias", slice(9,12)),
                              ("K_accel_bias", slice(12,15))):
                data = [np.linalg.norm(k[sl, :], ord="fro") for k in gains]
                row[block + "_fro_p50"] = pct(data, 50)
                row[block + "_fro_p95"] = pct(data, 95)
            row["NIS_p50"] = pct(nis, 50)
            row["NIS_p95"] = pct(nis, 95)
            pure_rows.append(row)
        write_csv(args.outdir / "state_coupling.csv", pure_rows)

        # The live adapter submits Kistler vx/vy together in these windows.
        # Attribute each row through the full joint Kalman gain; these are
        # first-order components of the joint update, not separate nonlinear replays.
        axis_groups = defaultdict(lambda: defaultdict(list))
        for (start, end, _, channel), records in update_groups.items():
            if channel != "KISTLER_VX_VY":
                continue
            for axis_index, axis_name in enumerate(("KISTLER_VX", "KISTLER_VY")):
                for r in records:
                    if r["update_accepted"] != "1":
                        continue
                    p = csv_matrix(r["P_before_225"], 15, 15)
                    rv = np.fromstring(r["R_update"], sep=";")
                    n = int(round(math.sqrt(len(rv))))
                    h = csv_matrix(r["H"], n, 15) if n else None
                    s = csv_matrix(r["S"], n, n) if n else None
                    innovation = np.fromstring(r["innovation"], sep=";")
                    rotation = csv_matrix(r["R_before_9"], 3, 3)
                    lever = np.fromstring(r["imu_in_base_xyz"], sep=";")
                    if (n != 2 or p is None or h is None or s is None or
                            innovation.size != 2 or rotation is None or lever.size != 3):
                        continue
                    gain = np.linalg.solve(s, h @ p).T
                    dx = gain[:, axis_index] * innovation[axis_index]
                    body_position = rotation.T @ dx[:3] - np.cross(dx[6:9], lever)
                    body_velocity = rotation.T @ dx[3:6]
                    actual = np.array([
                        float(r["dp_imu_map_x"]), float(r["dp_imu_map_y"]),
                        float(r["dp_imu_map_z"]), float(r["dv_map_x"]),
                        float(r["dv_map_y"]), float(r["dv_map_z"]),
                        float(r["dtheta_right_x"]), float(r["dtheta_right_y"]),
                        float(r["dtheta_right_z"]), float(r["dbg_x"]),
                        float(r["dbg_y"]), float(r["dbg_z"]), float(r["dba_x"]),
                        float(r["dba_y"]), float(r["dba_z"])])
                    total = gain @ innovation
                    axis_groups[(start, end, axis_name)]["dp_forward"].append(body_position[0])
                    axis_groups[(start, end, axis_name)]["dp_lateral"].append(body_position[1])
                    axis_groups[(start, end, axis_name)]["dp_norm"].append(np.linalg.norm(body_position))
                    axis_groups[(start, end, axis_name)]["dv_forward"].append(body_velocity[0])
                    axis_groups[(start, end, axis_name)]["dv_lateral"].append(body_velocity[1])
                    axis_groups[(start, end, axis_name)]["dv_norm"].append(np.linalg.norm(body_velocity))
                    axis_groups[(start, end, axis_name)]["dtheta_norm"].append(np.linalg.norm(dx[6:9]))
                    axis_groups[(start, end, axis_name)]["dbg_norm"].append(np.linalg.norm(dx[9:12]))
                    axis_groups[(start, end, axis_name)]["dba_norm"].append(np.linalg.norm(dx[12:15]))
                    axis_groups[(start, end, axis_name)]["innovation"].append(innovation[axis_index])
                    axis_groups[(start, end, axis_name)]["R"].append(rv[axis_index * 3])
                    axis_groups[(start, end, axis_name)]["joint_sum_error"].append(
                        np.linalg.norm(total - actual))
        axis_rows = []
        for (start, end, axis_name), fields in sorted(axis_groups.items()):
            row = {"window_start_s": start, "window_end_s": end,
                   "channel": axis_name, "accepted_hz": len(fields["dp_norm"]) / (end-start),
                   "accepted": len(fields["dp_norm"])}
            row["dp_forward_signed_sum_per_s"] = sum(fields["dp_forward"])/(end-start)
            row["dp_forward_abs_sum_per_s"] = sum(abs(x) for x in fields["dp_forward"])/(end-start)
            row["dp_lateral_signed_sum_per_s"] = sum(fields["dp_lateral"])/(end-start)
            row["dp_lateral_abs_sum_per_s"] = sum(abs(x) for x in fields["dp_lateral"])/(end-start)
            for name, data in fields.items():
                if name in ("innovation", "R"):
                    for q in (50, 95, 99, 100):
                        row[f"{name}_abs_p{q}"] = pct(np.abs(data), q)
                else:
                    for q in (50, 95, 99, 100):
                        row[f"{name}_abs_p{q}"] = pct(np.abs(data), q)
            axis_rows.append(row)
        write_csv(args.outdir / "kistler_axis_attribution.csv", axis_rows)

    delay_rows = []
    for (start, end, mode, channel), headers in delay_headers.items():
        delays = []
        for physical, virtuals in headers.items():
            positive = [x for x in virtuals if x >= physical]
            if positive:
                delays.append((max(positive) - physical) / 1e6)
        delay_rows.append({"window_start_s": start, "window_end_s": end,
            "mode": mode, "channel": channel, "physical_headers": len(headers),
            "last_update_delay_p50_ms": pct(delays, 50),
            "last_update_delay_p95_ms": pct(delays, 95),
            "last_update_delay_max_ms": pct(delays, 100)})
    write_csv(args.outdir / "update_absorption_delay.csv", delay_rows)
    write_csv(args.outdir / "periodic_updates.csv", periodic_rows)

    refusal_summary = []
    for (start, end, mode, channel), r in refusal_runs.items():
        refusal_summary.append({"window_start_s": start, "window_end_s": end,
            "mode": mode, "channel": channel,
            "attempted": sum(v for (a, b, m, c, _), v in reason_counts.items()
                             if (a, b, m, c) == (start, end, mode, channel)),
            "refusal_count": refusal_counts[(start, end, mode, channel)],
            "refusal_ratio": refusal_counts[(start, end, mode, channel)] /
                max(1, sum(v for (a, b, m, c, _), v in reason_counts.items()
                           if (a, b, m, c) == (start, end, mode, channel))),
            "max_consecutive_refusals": r["max_count"],
            "max_consecutive_duration_ms": r["max_duration_ms"]})
    write_csv(args.outdir / "velocity_refusal_summary.csv", refusal_summary)
    with (args.outdir / "velocity_refusal_reasons.csv").open("w", newline="") as f:
        w = csv.writer(f); w.writerow(["window_start_s", "window_end_s", "mode", "channel", "reason", "count"])
        for key, value in sorted(reason_counts.items()): w.writerow([*key, value])

    if far_metadata:
        far_rows = []
        for start, end in windows:
            m = ((far_metadata["source_t"] >= start) &
                 (far_metadata["source_t"] < end))
            status, counts = np.unique(far_metadata["status"][m], return_counts=True)
            far_rows.append({"window_start_s": start, "window_end_s": end,
                "source_samples": int(m.sum()),
                "status_counts": ";".join(f"{int(s)}:{int(c)}" for s, c in zip(status, counts)),
                "NDT_age_p50_ms": pct(far_metadata["ndt_age_s"][m] * 1000, 50),
                "NDT_age_p95_ms": pct(far_metadata["ndt_age_s"][m] * 1000, 95),
                "NDT_use_p50": pct(far_metadata["ndt_uses"][m], 50),
                "compute_p50_us": pct(far_metadata["step_us"][m], 50),
                "compute_p95_us": pct(far_metadata["step_us"][m], 95),
                "compute_max_us": pct(far_metadata["step_us"][m], 100),
                "R_x_p50_m2": pct(far_metadata["R_x"][m], 50),
                "R_y_p50_m2": pct(far_metadata["R_y"][m], 50),
                "R_z_p50_m2": pct(far_metadata["R_z"][m], 50),
                "R_yaw_p50_rad2": pct(far_metadata["R_yaw"][m], 50),
                "raw_residual_p95": pct(np.abs(far_metadata["res_d"][m]), 95)})
        write_csv(args.outdir / "far_lio_window_summary.csv", far_rows)
    if original_metadata:
        original_rows = []
        seed_bag_time = (seed_ns - args.bag_start_ns) / 1e9
        for start, end in windows:
            bag_begin, bag_end = start + seed_bag_time, end + seed_bag_time
            m = ((original_metadata["source_t"] >= bag_begin) &
                 (original_metadata["source_t"] < bag_end))
            gap = original_metadata["step_s"]
            gap_keep = (original_metadata["source_t"][:-1] >= bag_begin) & \
                       (original_metadata["source_t"][1:] < bag_end + .02)
            original_rows.append({"window_start_after_seed_s": start,
                "window_end_after_seed_s": end, "bag_start_s": bag_begin,
                "bag_end_s": bag_end, "source_samples": int(m.sum()),
                "sample_dt_p50_ms": pct(gap[gap_keep] * 1000, 50),
                "sample_dt_p95_ms": pct(gap[gap_keep] * 1000, 95),
                "max_sample_gap_ms": pct(gap[gap_keep] * 1000, 100),
                "reference_available": int(original_covers(start, end))})
        write_csv(args.outdir / "original_ekf_window_summary.csv", original_rows)

    try:
        import matplotlib.pyplot as plt
        colors = {"A": "black", "F5": "tab:blue", "periodic_single": "tab:orange",
            "periodic_far_reference": "tab:red", "periodic_bounded": "tab:green",
            "periodic_bounded_raw_hf_speed": "tab:purple", "FAR-LIO Kinematic": "tab:brown",
            ORIGINAL_MODE: "tab:cyan"}
        fig, axes = plt.subplots(2, 3, figsize=(17, 10))
        axes = axes.ravel()
        for wi, (start, end) in enumerate(windows):
            ax = axes.flat[wi]
            base = window_data[wi]["A"][0][0, 3:5]
            for mode in window_data[wi]:
                d = window_data[wi][mode][0]
                ax.plot(d[:, 3]-base[0], d[:, 4]-base[1], lw=.8,
                        color=colors[mode], label=mode)
            ax.set_title(f"seed + {start:g}–{end:g} s")
            ax.set_xlabel("base_link Δx map (m)"); ax.set_ylabel("base_link Δy map (m)")
            ax.axis("equal"); ax.grid(True, alpha=.25)
        axes.flat[0].legend(fontsize=7)
        fig.tight_layout(); fig.savefig(args.outdir / "xy_windows.png", dpi=170); plt.close(fig)

        fig, axes = plt.subplots(len(windows), 1, figsize=(14, 3*len(windows)), sharex=False)
        for wi, (start, end) in enumerate(windows):
            ax = axes[wi]
            for mode in window_data[wi]:
                d = window_data[wi][mode][0]
                t = (d[:, 0]-seed_ns)/1e9
                yaw = np.unwrap(quat_yaw(d[:, 18:22]))
                lateral_step = np.abs(np.diff(d[:, 4]) * (-np.sin(yaw[:-1])) +
                                      np.diff(d[:, 3]) * np.cos(yaw[:-1]))
                tc = .5*(t[:-1]+t[1:])
                ax.plot(tc, lateral_step, lw=.65, color=colors[mode], label=mode)
            ax.set_title(f"lateral base_link step, {start:g}–{end:g} s")
            ax.set_ylabel("|Δy_body| (m)"); ax.grid(True, alpha=.25)
        axes[-1].set_xlabel("seconds after seed Header")
        axes[0].legend(fontsize=7, ncol=3)
        fig.tight_layout(); fig.savefig(args.outdir / "lateral_steps.png", dpi=170); plt.close(fig)

        fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=False)
        plot_modes = list(dict.fromkeys(mode for rows in window_data.values() for mode in rows))
        for mode in plot_modes:
            if mode == "A":
                continue
            for wi, (start, end) in enumerate(windows):
                if mode not in window_data[wi]:
                    continue
                d = window_data[wi][mode][0]; a = window_data[wi]["A"][0]
                axes[0].plot((d[:, 0]-seed_ns)/1e9,
                    np.linalg.norm(d[:, 3:6]-a[:, 3:6], axis=1),
                    color=colors[mode], lw=.8, label=mode if wi == 0 else None)
                axes[1].plot((d[:, 0]-seed_ns)/1e9, d[:, 2]/1e6,
                    color=colors[mode], lw=.8)
                points = correction_curves.get((mode, wi), [])
                if points:
                    points.sort()
                    axes[2].plot([x[0] for x in points], [x[1] for x in points],
                        color=colors[mode], lw=.6, label=mode if wi == 0 else None)
        axes[0].set_ylabel("position offset from A (m)")
        axes[1].set_ylabel("state age (ms)")
        axes[2].set_xlabel("seconds after seed Header")
        axes[2].set_ylabel("accepted NDT frontier delta |Δp| after submit (m)")
        for ax in axes: ax.grid(True, alpha=.25)
        axes[0].legend(fontsize=7, ncol=3)
        fig.tight_layout(); fig.savefig(args.outdir / "candidate_offset_age.png", dpi=170); plt.close(fig)
    except Exception as e:
        (args.outdir / "plot_error.txt").write_text(str(e) + "\n")

    print(f"wrote I8-A4 analysis under {args.outdir}")


if __name__ == "__main__":
    main()
