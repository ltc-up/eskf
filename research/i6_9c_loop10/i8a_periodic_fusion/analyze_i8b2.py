#!/usr/bin/env python3
"""Compare strict A and Converter-output V1 over the six I8-A4 windows."""
import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze_i8a4 import load_states, norm_rows, pct  # noqa: E402
from analyze_i8a4 import quat_rot, quat_yaw  # noqa: E402


WINDOWS = [(836., 870.), (888., 910.), (921.214946, 941.214946),
           (974., 1000.), (1025., 1075.), (1121.214946, 1141.214946)]


def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def lag_ms(raw_t, raw_v, pred_t, pred_v, start, end):
    grid = np.arange(start + .5, end - .5, .01)
    if len(grid) < 100:
        return math.nan
    raw = np.interp(grid, raw_t, raw_v)
    best = (-np.inf, 0)
    for lag_ms_value in range(-200, 201, 2):
        pred = np.interp(grid + lag_ms_value / 1000., pred_t, pred_v)
        if np.std(raw) < 1e-8 or np.std(pred) < 1e-8:
            continue
        corr = float(np.corrcoef(raw, pred)[0, 1])
        if corr > best[0]:
            best = (corr, lag_ms_value)
    return float(best[1])


def window_metrics(data, covariance, start_s, end_s, seed_ns, reference=None):
    keep = ((data[:, 0] - seed_ns) / 1e9 >= start_s) & ((data[:, 0] - seed_ns) / 1e9 < end_s)
    d, p = data[keep], covariance[keep]
    if len(d) < 3:
        raise RuntimeError(f"too few samples in {start_s}:{end_s}")
    dt = np.diff((d[:, 0] - seed_ns) / 1e9)
    if np.any(dt <= 0):
        raise RuntimeError("duplicate or reversed output Header in states CSV")
    q = d[:, 18:22]
    r = quat_rot(q)
    qmid = q[:-1] + q[1:]
    qmid /= np.linalg.norm(qmid, axis=1)[:, None]
    rmid = quat_rot(qmid)
    delta_map = np.diff(d[:, 3:6], axis=0)
    delta_mid = np.einsum("nji,nj->ni", rmid, delta_map)
    body_v = d[:, 6:9]
    v0_mid = np.einsum("nji,njk,nk->ni", rmid, r[:-1], body_v[:-1])
    v1_mid = np.einsum("nji,njk,nk->ni", rmid, r[1:], body_v[1:])
    motion_resid = delta_mid - .5 * (v0_mid + v1_mid) * dt[:, None]
    yaw = np.unwrap(quat_yaw(q))
    yaw_resid = np.diff(yaw) - .5 * (d[:-1, 11] + d[1:, 11]) * dt
    map_v = np.einsum("nij,nj->ni", r, body_v)
    acc = np.diff(map_v, axis=0) / dt[:, None]
    jerk = np.diff(acc, axis=0) / (.5 * (dt[1:] + dt[:-1]))[:, None]
    speed = np.linalg.norm(body_v[:, :2], axis=1)
    omega = d[:, 11]
    speed_mid = .5 * (speed[:-1] + speed[1:])
    turn_rate = np.abs(.5 * (omega[:-1] + omega[1:]))
    straight = (speed_mid > 10.) & (turn_rate < .03)
    turn = (speed_mid > 10.) & (turn_rate > .08)
    lateral = np.abs(delta_mid[:, 1])
    xy_step = np.linalg.norm(delta_map[:, :2], axis=1)
    result = {
        "window_start_s": start_s, "window_end_s": end_s, "mode": "",
        "samples": len(d), "duplicate_headers": 0,
        "dt_p50_ms": pct(dt * 1000, 50), "dt_p95_ms": pct(dt * 1000, 95),
        "state_age_p50_ms": pct(d[:, 2] / 1e6, 50),
        "state_age_p95_ms": pct(d[:, 2] / 1e6, 95), "state_age_max_ms": pct(d[:, 2] / 1e6, 100),
        "speed_p50_mps": pct(speed, 50), "speed_p95_mps": pct(speed, 95),
        "xy_step_p95_m": pct(xy_step, 95), "xy_step_p99_m": pct(xy_step, 99),
        "xy_step_max_m": pct(xy_step, 100),
        "longitudinal_step_abs_p95_m": pct(np.abs(delta_mid[:, 0]), 95),
        "lateral_step_abs_p95_m": pct(lateral, 95), "lateral_step_abs_p99_m": pct(lateral, 99),
        "lateral_step_abs_max_m": pct(lateral, 100),
        "straight_gt10_samples": int(straight.sum()),
        "straight_lateral_step_p95_m": pct(lateral[straight], 95),
        "turn_gt10_samples": int(turn.sum()), "turn_lateral_step_p95_m": pct(lateral[turn], 95),
        "position_velocity_resid_norm_p95_m": pct(norm_rows(motion_resid), 95),
        "position_velocity_resid_lateral_p95_m": pct(np.abs(motion_resid[:, 1]), 95),
        "yaw_step_abs_p95_rad": pct(np.abs(np.diff(yaw)), 95),
        "yaw_step_abs_max_rad": pct(np.abs(np.diff(yaw)), 100),
        "yaw_omega_integral_resid_abs_p95_rad": pct(np.abs(yaw_resid), 95),
        "accel_map_norm_p95_mps2": pct(norm_rows(acc), 95),
        "jerk_map_norm_p95_mps3": pct(norm_rows(jerk), 95),
    }
    for j, name in enumerate(("position", "velocity", "attitude", "gyro_bias", "accel_bias")):
        diag = p[:, 3*j:3*j+3]
        result[f"P_{name}_diag_mean"] = float(np.mean(diag))
        result[f"P_{name}_diag_p95"] = pct(diag.ravel(), 95)
    return result, d, p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("states", type=Path)
    ap.add_argument("updates", type=Path)
    ap.add_argument("events", type=Path)
    ap.add_argument("converter_samples", type=Path)
    ap.add_argument("predictions", type=Path)
    ap.add_argument("seed_ns", type=int)
    ap.add_argument("outdir", type=Path)
    args = ap.parse_args()
    args.outdir.mkdir(parents=True, exist_ok=True)
    states, covariance = load_states(args.states)
    if "A_REFERENCE" not in states or "V1" not in states:
        raise RuntimeError(f"missing A_REFERENCE/V1, found {sorted(states)}")
    seed = args.seed_ns
    rows = []
    for begin, end in WINDOWS:
        ref = states["A_REFERENCE"][(states["A_REFERENCE"][:, 0] - seed >= begin * 1e9) &
                                    (states["A_REFERENCE"][:, 0] - seed < end * 1e9)]
        for mode in ("A_REFERENCE", "V1"):
            metric, d, p = window_metrics(states[mode], covariance[mode],
                                           begin, end, seed, ref)
            metric["mode"] = "A" if mode == "A_REFERENCE" else "V1"
            if mode == "V1":
                r = ref
                if len(d) != len(r) or not np.array_equal(d[:, 0], r[:, 0]):
                    raise RuntimeError(f"100Hz slot mismatch in {begin}:{end}")
                pos = norm_rows(d[:, 3:6] - r[:, 3:6])
                vel = norm_rows(d[:, 6:9] - r[:, 6:9])
                q0, q1 = d[:, 18:22], r[:, 18:22]
                qdot = np.clip(np.abs(np.sum(q0*q1, axis=1) /
                    (np.linalg.norm(q0, axis=1)*np.linalg.norm(q1, axis=1))), 0., 1.)
                metric["position_offset_vs_A_p95_m"] = pct(pos, 95)
                metric["position_offset_vs_A_max_m"] = pct(pos, 100)
                metric["velocity_offset_vs_A_p95_mps"] = pct(vel, 95)
                metric["attitude_offset_vs_A_p95_rad"] = pct(2*np.arccos(qdot), 95)
                metric["P_diag_offset_vs_A_p95"] = pct(np.abs(p-covariance["A_REFERENCE"][
                    (states["A_REFERENCE"][:, 0] - seed >= begin * 1e9) &
                    (states["A_REFERENCE"][:, 0] - seed < end * 1e9)]).ravel(), 95)
            else:
                for field in ("position_offset_vs_A_p95_m", "position_offset_vs_A_max_m",
                              "velocity_offset_vs_A_p95_mps", "attitude_offset_vs_A_p95_rad",
                              "P_diag_offset_vs_A_p95"):
                    metric[field] = 0.
            rows.append(metric)

    update_rows = read_rows(args.updates)
    update_summary = []
    for wi, (begin, end) in enumerate(WINDOWS):
        for mode in ("A", "V1"):
            chosen = [r for r in update_rows if r["mode"] == mode and
                      begin <= (int(r["stamp_ns"])-seed)*1e-9 < end]
            if not chosen:
                continue
            nis = np.asarray([float(r["nis"]) for r in chosen if r["nis"] not in ("", "nan")])
            lat = np.asarray([abs(float(r["dp_base_body_y"])) for r in chosen])
            dpos = np.asarray([np.linalg.norm([float(r["dp_base_body_x"]),
                                               float(r["dp_base_body_y"])]) for r in chosen])
            accepted = np.asarray([r["accepted"] == "1" for r in chosen])
            update_summary.append({
                "window_start_s": begin, "window_end_s": end, "mode": mode,
                "attempted": len(chosen), "accepted": int(accepted.sum()),
                "accept_fraction": float(accepted.mean()),
                "NIS_mean": float(np.mean(nis)) if len(nis) else math.nan,
                "NIS_p95": pct(nis, 95),
                "pure_update_base_lateral_abs_p95_m": pct(lat, 95),
                "pure_update_base_xy_norm_p95_m": pct(dpos, 95),
                "R_x_mps2": float(chosen[0]["R"].split(";")[0]) if chosen[0]["R"] else math.nan,
                "R_y_mps2": float(chosen[0]["R"].split(";")[-1]) if chosen[0]["R"] else math.nan,
            })

    event_rows = read_rows(args.events)
    event_summary = []
    for begin, end in WINDOWS:
        for mode in ("A", "V1"):
            for source in sorted(set(r["source"] for r in event_rows
                                     if r["mode"] == mode)):
                chosen = [r for r in event_rows if r["mode"] == mode and
                          r["source"] == source and
                          begin <= (int(r["stamp_ns"])-seed)*1e-9 < end]
                if chosen:
                    event_summary.append({
                        "window_start_s": begin, "window_end_s": end,
                        "mode": mode, "source": source, "attempted": len(chosen),
                        "accepted": sum(r["accepted"] == "1" for r in chosen),
                        "fused": sum(r["fused"] == "1" for r in chosen),
                        "NIS_mean": float(np.mean([float(r["nis"]) for r in chosen])),
                        "NIS_p95": pct([float(r["nis"]) for r in chosen], 95),
                    })

    sample_rows = read_rows(args.converter_samples)
    pred_rows = read_rows(args.predictions)
    filter_rows = []
    for axis, flag in (("x", "use_x"), ("y", "use_y")):
        for begin, end in WINDOWS:
            raw = [r for r in sample_rows if r[flag] == "1" and
                   begin <= (int(r["stamp_ns"])-seed)*1e-9 < end]
            pred = [r for r in pred_rows if r[flag] == "1" and
                    begin <= (int(r["output_stamp_ns"])-seed)*1e-9 < end]
            if not raw or not pred:
                continue
            raw_t = np.asarray([(int(r["stamp_ns"])-seed)*1e-9 for r in raw])
            raw_v = np.asarray([float(r[f"raw_{axis}"]) for r in raw])
            out_t = np.asarray([(int(r["output_stamp_ns"])-seed)*1e-9 for r in pred])
            out_v = np.asarray([float(r[f"predicted_{axis}"]) for r in pred])
            ages = np.asarray([float(r["age_ms"]) for r in pred])
            sample_f = np.asarray([float(r[f"filtered_{axis}"]) for r in raw])
            sample_raw = np.asarray([float(r[f"raw_{axis}"]) for r in raw])
            filter_rows.append({
                "window_start_s": begin, "window_end_s": end, "axis": axis,
                "raw_samples": len(raw), "converter_output_samples": len(pred),
                "Converter_filter_step_abs_p95_mps": pct(np.abs(np.diff(sample_f)), 95),
                "raw_step_abs_p95_mps": pct(np.abs(np.diff(sample_raw)), 95),
                "query_age_p50_ms": pct(ages, 50), "query_age_p95_ms": pct(ages, 95),
                "query_age_max_ms": pct(ages, 100),
                "raw_to_sample_filter_peak_corr_lag_ms": lag_ms(raw_t, raw_v, raw_t, sample_f, begin, end),
                "raw_to_query_output_peak_corr_lag_ms": lag_ms(raw_t, raw_v, out_t, out_v, begin, end),
            })

    for name, content in (("metrics_windows.json", rows),
                          ("pure_update_summary.json", update_summary),
                          ("fusion_events_summary.json", event_summary),
                          ("converter_dynamics_summary.json", filter_rows)):
        (args.outdir / name).write_text(json.dumps(content, indent=2) + "\n")
    print(json.dumps({
        "metrics": [{k: r[k] for k in ("window_start_s", "mode", "lateral_step_abs_p95_m",
            "position_velocity_resid_lateral_p95_m", "jerk_map_norm_p95_mps3",
            "position_offset_vs_A_p95_m", "state_age_p95_ms") if k in r}
            for r in rows],
        "updates": update_summary, "dynamics": filter_rows,
    }, indent=2))


if __name__ == "__main__":
    main()
