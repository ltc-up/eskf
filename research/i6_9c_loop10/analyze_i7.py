#!/usr/bin/env python3
"""Summarize a completed isolated Loop10 A/B/C capture."""
import csv
import gzip
import json
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def read_csv(path):
    with gzip.open(path, "rt", newline="") as f:
        return list(csv.DictReader(f))


def stats(values):
    x = np.asarray(values, dtype=float)
    x = x[np.isfinite(x)]
    if not len(x):
        return {k: None for k in ("p50", "p95", "p99", "max")}
    return {"p50": float(np.percentile(x, 50)), "p95": float(np.percentile(x, 95)),
            "p99": float(np.percentile(x, 99)), "max": float(np.max(x))}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_candidate(run, name):
    rows = read_csv(run / "telemetry" / f"i7_{name}.csv.gz")
    d = np.array([[float(r[f"v{i}"]) for i in range(13)] for r in rows])
    return {"rows": rows, "stamp": d[:, 0].astype(np.int64), "p": d[:, 1:4],
            "yaw": d[:, 4], "v": d[:, 5:8], "recv": d[:, 12].astype(np.int64)}


def unique_stream(s):
    last = {}
    for i, stamp in enumerate(s["stamp"]):
        last[int(stamp)] = i
    idx = np.array(sorted(last.values()), dtype=int)
    return {k: v[idx] for k, v in s.items() if isinstance(v, np.ndarray) and len(v) == len(s["stamp"])}


def motion_metrics(stream):
    s = unique_stream(stream)
    dt = np.diff(s["stamp"]) * 1e-9
    dp = np.diff(s["p"][:, :2], axis=0)
    yaw_mid = s["yaw"][:-1] + 0.5 * wrap(np.diff(s["yaw"]))
    forward = dp[:, 0] * np.cos(yaw_mid) + dp[:, 1] * np.sin(yaw_mid)
    lateral = -dp[:, 0] * np.sin(yaw_mid) + dp[:, 1] * np.cos(yaw_mid)
    step = np.linalg.norm(dp, axis=1)
    regular = (dt >= 0.0075) & (dt <= 0.0125)
    usable = (dt > 0) & (dt <= 0.03)
    vmid = 0.5 * (s["v"][:-1, :2] + s["v"][1:, :2])
    vm = np.column_stack((np.cos(yaw_mid) * vmid[:, 0] - np.sin(yaw_mid) * vmid[:, 1],
                          np.sin(yaw_mid) * vmid[:, 0] + np.cos(yaw_mid) * vmid[:, 1]))
    verr = np.linalg.norm(dp / dt[:, None] - vm, axis=1)
    speed = np.linalg.norm(vmid, axis=1)
    rev = usable & (speed > 1.0) & (forward < -0.002)
    tracking = s.get("tracking", np.ones(len(s["stamp"]), dtype=bool))
    stable = usable & tracking[:-1] & tracking[1:] & (speed > 1.0)
    return s, {
        "messages": int(len(stream["stamp"])), "unique_headers": int(len(s["stamp"])),
        "repeat_headers": int(len(stream["stamp"]) - len(s["stamp"])),
        "descending_headers_in_stream": int(np.sum(np.diff(stream["stamp"]) < 0)),
        "frequency_hz": float((len(s["stamp"]) - 1) / ((s["stamp"][-1] - s["stamp"][0]) * 1e-9)),
        "header_interval_s": stats(dt), "xy_step_m_10ms": stats(step[regular]),
        "forward_step_abs_m_10ms": stats(np.abs(forward[regular])),
        "lateral_step_abs_m_10ms": stats(np.abs(lateral[regular])),
        "yaw_step_abs_rad_10ms": stats(np.abs(wrap(np.diff(s["yaw"])))[regular]),
        "reverse_samples_count": int(np.sum(rev)),
        "reverse_distance_m": float(np.sum(-forward[rev])),
        "position_derivative_vs_twist_error_m_s": stats(verr[usable]),
        "tracking_motion_xy_step_m_10ms": stats(step[regular & tracking[:-1] & tracking[1:]]),
        "tracking_motion_lateral_step_abs_m_10ms": stats(np.abs(lateral[regular & tracking[:-1] & tracking[1:]])),
        "tracking_motion_velocity_consistency_error_m_s": stats(verr[stable]),
        "motion_samples_speed_over_1mps": int(np.sum(usable & (speed > 1.0))),
    }


def main():
    run = Path(sys.argv[1]).resolve()
    out = run / "analysis"
    out.mkdir(exist_ok=True)
    names = ["b_delay_0ms", "b_delay_10ms"] + [
        f"c_tau{tau}_delay_{delay}ms" for tau in (20, 50, 100, 200) for delay in (0, 10)]
    raw = {n: load_candidate(run, n) for n in names}
    diagnostics = read_csv(run / "telemetry" / "diagnostics.csv.gz")
    state_rows = sorted((int(r["v5"]), r["v3"]) for r in diagnostics
                        if r["v1"] == "eskf_localizer/state")
    state_time = np.array([x[0] for x in state_rows], dtype=np.int64)
    state_value = np.array([x[1] for x in state_rows], dtype=object)
    state_counts = {}
    for state in state_value:
        state_counts[state] = state_counts.get(state, 0) + 1
    state_transitions = []
    previous_state = None
    for recv, state in state_rows:
        if state != previous_state:
            state_transitions.append({"receive_monotonic_ns": recv, "state": state})
            previous_state = state
    for s in raw.values():
        idx = np.searchsorted(state_time, s["recv"], side="right") - 1
        valid = idx >= 0
        aligned = np.full(len(idx), "UNKNOWN", dtype=object)
        aligned[valid] = state_value[idx[valid]]
        s["tracking"] = aligned == "TRACKING"
    data, metrics = {}, {}
    for n, s in raw.items():
        data[n], metrics[n] = motion_metrics(s)

    odom = read_csv(run / "telemetry" / "odom.csv.gz")
    a_last = {}
    a_groups = {}
    descending = 0
    prior = None
    for r in odom:
        stamp = int(float(r["v0"]))
        if prior is not None and stamp < prior:
            descending += 1
        prior = stamp
        a_last[stamp] = [float(r[f"v{i}"]) for i in range(1, 16)]
        a_groups.setdefault(stamp, []).append(r)
    same_stamp_xy, same_stamp_yaw, same_header_rows = [], [], []
    for group in a_groups.values():
        if len(group) > 1:
            first, last = group[0], group[-1]
            dx = float(last["v1"]) - float(first["v1"])
            dy = float(last["v2"]) - float(first["v2"])
            yaw_delta = abs(wrap(float(last["v4"]) - float(first["v4"])))
            yaw = float(first["v4"])
            same_stamp_xy.append(math.hypot(dx, dy))
            same_stamp_yaw.append(yaw_delta)
            same_header_rows.append((int(float(first["v0"])), dx, dy,
                                     dx * math.cos(yaw) + dy * math.sin(yaw),
                                     -dx * math.sin(yaw) + dy * math.cos(yaw), yaw_delta))

    result = {
        "run": str(run), "streams": metrics,
        "state_diagnostic_samples": state_counts,
        "state_transitions": state_transitions,
        "raw_A": {"messages": len(odom), "unique_headers": len(a_last),
                  "repeated_header_events": len(odom) - len(a_last),
                  "descending_headers_in_stream": descending},
        "raw_A_same_header_net_update": {
            "groups_with_multiple_rows": len(same_stamp_xy),
            "xy_m": stats(same_stamp_xy), "yaw_rad": stats(same_stamp_yaw)},
        "pairs": {},
    }
    with (out / "raw_A_same_header_corrections.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp_ns", "dx_map_m", "dy_map_m", "forward_m", "lateral_m", "yaw_delta_rad"])
        w.writerows(same_header_rows)
    pairs = [("b_delay_0ms", "b_delay_10ms")]
    pairs += [(f"c_tau{t}_delay_0ms", f"c_tau{t}_delay_10ms") for t in (20, 50, 100, 200)]
    for left, right in pairs:
        x, y = data[left], data[right]
        xi = {int(t): i for i, t in enumerate(x["stamp"])}
        yi = {int(t): i for i, t in enumerate(y["stamp"])}
        common = sorted(set(xi) & set(yi))
        pos, arrival = [], []
        raw_err = []
        for t in common:
            i, j = xi[t], yi[t]
            pos.append(np.linalg.norm(x["p"][i, :2] - y["p"][j, :2]))
            arrival.append((y["recv"][j] - x["recv"][i]) * 1e-6)
            if t in a_last:
                av = a_last[t]
                raw_err.append(np.linalg.norm(y["p"][j, :2] - np.array(av[:2])))
        result["pairs"][f"{left}__{right}"] = {
            "common_headers": len(common), "same_header_xy_delta_m": stats(pos),
            "arrival_difference_ms": stats(arrival),
            "right_xy_error_to_raw_A_final_m": stats(raw_err)}
    for tau in (20, 50, 100, 200):
        for delay in (0, 10):
            cn, bn = f"c_tau{tau}_delay_{delay}ms", f"b_delay_{delay}ms"
            c, b = data[cn], data[bn]
            ci = {int(t): i for i, t in enumerate(c["stamp"])}
            bi = {int(t): i for i, t in enumerate(b["stamp"])}
            common = sorted(set(ci) & set(bi))
            pos, yaw, vel, raw_err = [], [], [], []
            for t in common:
                i, j = ci[t], bi[t]
                pos.append(np.linalg.norm(c["p"][i, :2] - b["p"][j, :2]))
                yaw.append(abs(wrap(c["yaw"][i] - b["yaw"][j])))
                vel.append(np.linalg.norm(c["v"][i, :2] - b["v"][j, :2]))
                if t in a_last:
                    av = a_last[t]
                    raw_err.append(np.linalg.norm(c["p"][i, :2] - np.array(av[:2])))
            result["pairs"][f"{cn}__{bn}"] = {
                "common_headers": len(common), "xy_tracking_error_m": stats(pos),
                "yaw_tracking_error_rad": stats(yaw), "velocity_tracking_error_m_s": stats(vel),
                "xy_error_to_raw_A_final_m": stats(raw_err)}

    target = np.array([-179.0, 423.0])
    b = data["b_delay_10ms"]
    dist = np.linalg.norm(b["p"][:, :2] - target, axis=1)
    n = int(np.argmin(dist))
    result["target_xy"] = {"target": target.tolist(), "nearest": b["p"][n, :2].tolist(),
                           "stamp_ns": int(b["stamp"][n]), "distance_m": float(dist[n])}
    (out / "summary.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    with (out / "candidate_metrics.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stream", "metric", "value_json"])
        for name, values in metrics.items():
            for metric, value in values.items():
                w.writerow([name, metric, json.dumps(value, sort_keys=True)])

    fig, ax = plt.subplots(3, 1, figsize=(13, 11), constrained_layout=True)
    for name in names:
        s = data[name]
        ax[0].plot(s["p"][:, 0], s["p"][:, 1], lw=0.55, label=name)
    ax[0].set_aspect("equal", adjustable="datalim")
    ax[0].set_xlabel("map x (m)"); ax[0].set_ylabel("map y (m)")
    ax[0].set_title("Loop10 0–600s output candidates")
    ax[0].legend(fontsize=5, ncol=2)
    b = data["b_delay_10ms"]
    for tau in (20, 50, 100, 200):
        c = data[f"c_tau{tau}_delay_10ms"]
        ix = {int(t): i for i, t in enumerate(c["stamp"])}
        common = [int(t) for t in b["stamp"] if int(t) in ix]
        bi = {int(t): i for i, t in enumerate(b["stamp"])}
        e = [np.linalg.norm(c["p"][ix[t], :2] - b["p"][bi[t], :2]) for t in common]
        ax[1].plot((np.asarray(common) - b["stamp"][0]) * 1e-9, e, lw=0.7, label=f"C tau={tau}ms")
    ax[1].set_xlabel("seconds from first B Header"); ax[1].set_ylabel("XY difference from B10 (m)")
    ax[1].set_title("C tracking offset")
    ax[1].legend()
    b = data["b_delay_10ms"]
    for tau in (20, 50, 100, 200):
        c = data[f"c_tau{tau}_delay_10ms"]
        ci = {int(t): i for i, t in enumerate(c["stamp"])}
        bi = {int(t): i for i, t in enumerate(b["stamp"])}
        common = sorted(set(ci) & set(bi))
        lateral = []
        for t in common:
            i, j = ci[t], bi[t]
            delta = c["p"][i, :2] - b["p"][j, :2]
            yaw = b["yaw"][j]
            lateral.append(-delta[0] * math.sin(yaw) + delta[1] * math.cos(yaw))
        tt = (np.asarray(common) - b["stamp"][0]) * 1e-9
        ax[2].plot(tt, lateral, lw=0.65, label=f"C tau={tau}ms lateral")
    ax[2].set_xlabel("seconds from first B Header")
    ax[2].set_ylabel("C−B lateral difference (m)")
    ax[2].set_title("Lateral output correction relative to B10")
    ax[2].legend(ncol=2, fontsize=7)
    fig.savefig(out / "i7_candidate_comparison.png", dpi=160)
    plt.close(fig)
    print(json.dumps({"summary": str(out / "summary.json"),
                      "metrics": str(out / "candidate_metrics.csv"),
                      "plot": str(out / "i7_candidate_comparison.png"),
                      "target_distance_m": result["target_xy"]["distance_m"]}, indent=2))


if __name__ == "__main__":
    main()
