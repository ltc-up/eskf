#!/usr/bin/env python3
"""Analyze the focused I7-B AB4 Loop10 capture against the recorded production EKF."""
import csv
import gzip
import json
import math
import re
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def stats(x):
    a = np.asarray(x, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {k: None for k in ("p50", "p95", "p99", "max")}
    return {"p50": float(np.percentile(a, 50)), "p95": float(np.percentile(a, 95)),
            "p99": float(np.percentile(a, 99)), "max": float(np.max(a))}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read_odom(path, formal=False):
    rows = []
    with gzip.open(path, "rt", newline="") as f:
        for r in csv.DictReader(f):
            if formal:
                rows.append([int(r["v0"]), *[float(r[f"v{i}"]) for i in range(1, 16)]])
            else:
                rows.append([int(r["v0"]), *[float(r[f"v{i}"]) for i in range(1, 13)]])
    a = np.asarray(rows, dtype=float)
    return {"stamp": a[:, 0].astype(np.int64), "p": a[:, 1:4], "yaw": a[:, 4],
            "v": a[:, 5:8], "recv": a[:, -1].astype(np.int64), "raw": a}


def unique_last(s):
    last = {}
    for i, t in enumerate(s["stamp"]):
        last[int(t)] = i
    idx = np.asarray([last[t] for t in sorted(last)], dtype=int)
    return {k: v[idx] for k, v in s.items() if isinstance(v, np.ndarray) and len(v) == len(s["stamp"])}


def motion_metrics(s):
    s = unique_last(s)
    dt = np.diff(s["stamp"]) * 1e-9
    dp = np.diff(s["p"][:, :2], axis=0)
    yaw_mid = s["yaw"][:-1] + 0.5 * wrap(np.diff(s["yaw"]))
    forward = dp[:, 0] * np.cos(yaw_mid) + dp[:, 1] * np.sin(yaw_mid)
    lateral = -dp[:, 0] * np.sin(yaw_mid) + dp[:, 1] * np.cos(yaw_mid)
    speed = np.linalg.norm(0.5 * (s["v"][:-1, :2] + s["v"][1:, :2]), axis=1)
    vmid = 0.5 * (s["v"][:-1, :2] + s["v"][1:, :2])
    vmap = np.column_stack((np.cos(yaw_mid)*vmid[:, 0]-np.sin(yaw_mid)*vmid[:, 1],
                            np.sin(yaw_mid)*vmid[:, 0]+np.cos(yaw_mid)*vmid[:, 1]))
    velocity_error = np.linalg.norm(dp / np.maximum(dt[:, None], 1e-12) - vmap, axis=1)
    yaw_rate = np.abs(wrap(np.diff(s["yaw"]))) / np.maximum(dt, 1e-12)
    regular = (dt >= 0.0075) & (dt <= 0.0125)
    moving = (dt > 0) & (dt <= 0.03) & (speed > 1.0)
    straight_fast = moving & (speed >= 10.0) & (yaw_rate < 0.05)
    curve_fast = moving & (speed >= 10.0) & (yaw_rate >= 0.05)
    return s, {
        "messages": int(len(s["stamp"])), "header_rate_hz": float((len(s["stamp"])-1) /
             max((s["stamp"][-1]-s["stamp"][0])*1e-9, 1e-9)),
        "header_interval_s": stats(dt),
        "xy_step_m_10ms": stats(np.linalg.norm(dp, axis=1)[regular]),
        "forward_step_signed_m_10ms": stats(forward[regular]),
        "lateral_step_signed_m_10ms": stats(lateral[regular]),
        "lateral_step_abs_m_10ms": stats(np.abs(lateral[regular])),
        "body_lateral_velocity_change_m_s_10ms": stats(np.abs(np.diff(s["v"][:, 1]))[regular]),
        "yaw_step_abs_rad_10ms": stats(np.abs(wrap(np.diff(s["yaw"])))[regular]),
        "reverse_samples_gt_1mps": int(np.sum(moving & (forward < -0.002))),
        "reverse_distance_m_gt_1mps": float(np.sum(-forward[moving & (forward < -0.002)])),
        "position_derivative_vs_body_twist_error_m_s": stats(velocity_error[(dt > 0) & (dt <= .03)]),
        "straight_fast_samples": int(np.sum(straight_fast)),
        "straight_fast_lateral_abs_m": stats(np.abs(lateral[straight_fast])),
        "curve_fast_samples": int(np.sum(curve_fast)),
        "curve_fast_lateral_abs_m": stats(np.abs(lateral[curve_fast])),
    }


def interp_pose(s, query_ns):
    t = s["stamp"].astype(np.float64)
    q = np.asarray(query_ns, dtype=np.float64)
    valid = (q >= t[0]) & (q <= t[-1])
    out = {k: np.full(len(q), np.nan) for k in ("x", "y", "yaw", "vx", "vy")}
    yaw_unwrap = np.unwrap(s["yaw"])
    for key, col in (("x", 0), ("y", 1)):
        out[key][valid] = np.interp(q[valid], t, s["p"][:, col])
    out["yaw"][valid] = wrap(np.interp(q[valid], t, yaw_unwrap))
    for key, col in (("vx", 0), ("vy", 1)):
        out[key][valid] = np.interp(q[valid], t, s["v"][:, col])
    return out, valid


def read_original(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if r["topic"] != "/localization/pose_twist_fusion_filter/kinematic_state":
                continue
            t = float(r["header_time_s"])
            if not 800 <= t <= 1180:
                continue
            rows.append([t, float(r["x"]), float(r["y"]), float(r["z"]), float(r["yaw"]),
                         float(r["vx"] or 0), float(r["vy"] or 0), float(r["wz"] or 0)])
    a = np.asarray(rows)
    order = np.argsort(a[:, 0], kind="stable")
    a = a[order]
    return {"time": a[:, 0], "p": a[:, 1:4], "yaw": a[:, 4], "v": a[:, 5:7], "wz": a[:, 7]}


def event_analysis(path, bag_start_ns, b0, target_intervals):
    buckets = {}
    top = []
    detail_rows = []
    lever = np.array([1.465, 0.172])
    bt = b0["stamp"].astype(np.float64)
    byaw = np.unwrap(b0["yaw"])
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            stamp = int(r["event_stamp_ns"])
            before_ns = int(r["frontier_before_ns"])
            after_ns = int(r["frontier_after_ns"])
            et = (stamp - bag_start_ns) * 1e-9
            if not any(lo <= et <= hi for lo, hi in target_intervals):
                continue
            source = r["source"]
            age = float(r["frontier_age_ms"])
            dx, dy = float(r["dx"]), float(r["dy"])
            forward, lateral = float(r["forward"]), float(r["lateral"])
            replayed = int(r["replayed"])
            accepted = int(r["accepted"])
            # Use the simultaneously captured raw posterior yaw at each frontier to
            # estimate the horizontal IMU-to-base lever-arm rotation term.
            # Use the nearest earlier B0 orientation as the pre-event heading, then
            # apply the exact trace-recorded yaw correction. Full roll/pitch are not
            # recorded in this compact trace, so this is explicitly planar-only.
            yaw_idx = np.searchsorted(bt, before_ns, side="left") - 1
            yaw0 = byaw[yaw_idx] if yaw_idx >= 0 else float("nan")
            dyaw = float(r["dyaw"])
            yaw1 = yaw0 + dyaw
            if np.isfinite(yaw0) and np.isfinite(yaw1):
                r0 = np.array([[np.cos(yaw0), -np.sin(yaw0)],
                               [np.sin(yaw0), np.cos(yaw0)]]) @ lever
                r1 = np.array([[np.cos(yaw1), -np.sin(yaw1)],
                               [np.sin(yaw1), np.cos(yaw1)]]) @ lever
                lever_delta = -(r1 - r0)
                lever_forward = lever_delta[0] * np.cos(yaw0) + lever_delta[1] * np.sin(yaw0)
                lever_lateral = -lever_delta[0] * np.sin(yaw0) + lever_delta[1] * np.cos(yaw0)
            else:
                lever_forward = lever_lateral = float("nan")
            delayed = before_ns > stamp
            family = "IMU_PROPAGATION" if source == "IMU" else ("DELAYED_REPLAY" if delayed else "IN_ORDER_OBSERVATION")
            b = buckets.setdefault(source if source != "IMU" else "IMU_PROPAGATION", {"all": [], "accepted": [], "delayed": [],
                    "forward": [], "lateral": [], "delayed_forward": [], "delayed_lateral": [],
                    "in_order_forward": [], "in_order_lateral": [],
                    "lever_forward": [], "lever_lateral": [],
                    "accepted_count": 0, "rejected_count": 0, "delayed_count": 0})
            magnitude = math.hypot(forward, lateral)
            b["all"].append(magnitude)
            b["forward"].append(abs(forward))
            b["lateral"].append(abs(lateral))
            if source != "IMU":
                b["lever_forward"].append(abs(lever_forward))
                b["lever_lateral"].append(abs(lever_lateral))
                b["accepted_count"] += accepted
                b["rejected_count"] += 1 - accepted
            if delayed:
                b["delayed"].append(magnitude)
                b["delayed_forward"].append(abs(forward))
                b["delayed_lateral"].append(abs(lateral))
                b["delayed_count"] += 1
            else:
                b["in_order_forward"].append(abs(forward))
                b["in_order_lateral"].append(abs(lateral))
            if accepted:
                b["accepted"].append(magnitude)
            detail_rows.append([et, source, r["reason"], family, age, replayed, accepted,
                                forward, lateral, lever_forward, lever_lateral, r["nis"],
                                r["innovation0"], r["innovation1"], r["innovation2"],
                                r["innovation3"], r["innovation4"], r["innovation5"]])
            top.append((abs(lateral), et, source, r["reason"], age, replayed,
                        forward, lateral, lever_lateral, r["nis"], accepted))
    summary = {}
    for source, b in buckets.items():
        summary[source] = {"event_count": len(b["all"]), "accepted": b["accepted_count"],
            "rejected": b["rejected_count"], "delayed_replay_count": b["delayed_count"],
            "frontier_delta_xy_m": stats(b["all"]),
            "abs_forward_delta_m": stats(b["forward"]), "abs_lateral_delta_m": stats(b["lateral"]),
            "abs_yaw_only_lever_forward_m": stats(b["lever_forward"]),
            "abs_yaw_only_lever_lateral_m": stats(b["lever_lateral"]),
            "delayed_abs_forward_delta_m": stats(b["delayed_forward"]),
            "delayed_abs_lateral_delta_m": stats(b["delayed_lateral"]),
            "in_order_abs_forward_delta_m": stats(b["in_order_forward"]),
            "in_order_abs_lateral_delta_m": stats(b["in_order_lateral"]),
            "delayed_replay_xy_m": stats(b["delayed"])}
    top.sort(reverse=True)
    return summary, top[:100], detail_rows


def main():
    run = Path(sys.argv[1]).resolve()
    original_path = Path(sys.argv[2]).resolve()
    out = run / "analysis"
    out.mkdir(exist_ok=True)
    env = (run / "run_environment.txt").read_text()
    bag_start = int(re.search(r"bag_start_ns=(\d+)", env).group(1)) if "bag_start_ns=" in env else 1792252424310191843
    # The existing runner manifest predates this helper field; confirm against the bag.
    bag_start = 1792252424310191843
    events = [(925.0, 945.0), (1125.0, 1145.0)]
    raw_a = read_odom(run / "telemetry" / "odom.csv.gz", formal=True)
    streams = {
        "A_raw": raw_a,
        "B0": read_odom(run / "telemetry" / "i7_b_delay_0ms.csv.gz"),
        "C20": read_odom(run / "telemetry" / "i7_c_tau20_delay_0ms.csv.gz"),
        "C50": read_odom(run / "telemetry" / "i7_c_tau50_delay_0ms.csv.gz"),
    }
    original = read_original(original_path)
    data, metric = {}, {}
    for name, stream in streams.items():
        data[name], metric[name] = motion_metrics(stream)
    # A is evaluated both as its event stream and as a fixed 100 Hz interpolation.
    a_final = unique_last(raw_a)
    b0 = data["B0"]
    grid = b0["stamp"]
    a100p, valid_a = interp_pose(a_final, grid)
    a100 = {"stamp": grid[valid_a], "p": np.column_stack((a100p["x"][valid_a],
             a100p["y"][valid_a], np.zeros(np.sum(valid_a)))), "yaw": a100p["yaw"][valid_a],
             "v": np.column_stack((a100p["vx"][valid_a], a100p["vy"][valid_a],
                                   np.zeros(np.sum(valid_a))))}
    _, metric["A_100Hz"] = motion_metrics(a100)
    data["A_100Hz"] = a100
    duplicate_groups = {}
    first, last = {}, {}
    for i, t in enumerate(raw_a["stamp"]):
        t = int(t)
        first.setdefault(t, i)
        last[t] = i
        duplicate_groups[t] = duplicate_groups.get(t, 0) + 1
    same_rows = []
    for t, n in duplicate_groups.items():
        if n <= 1:
            continue
        i, j = first[t], last[t]
        dx = raw_a["p"][j, 0] - raw_a["p"][i, 0]
        dy = raw_a["p"][j, 1] - raw_a["p"][i, 1]
        dyaw = float(wrap(raw_a["yaw"][j] - raw_a["yaw"][i]))
        yaw0 = raw_a["yaw"][i]
        same_rows.append([(t-bag_start)*1e-9, t, n, math.hypot(dx, dy),
                          dx*np.cos(yaw0)+dy*np.sin(yaw0),
                          -dx*np.sin(yaw0)+dy*np.cos(yaw0), abs(dyaw)])
    same = np.asarray(same_rows) if same_rows else np.empty((0, 7))
    raw_desc = int(np.sum(np.diff(raw_a["stamp"]) < 0))
    # Compare only on shared actual Header times, and separately on a common 100 Hz grid.
    a_map = {int(t): i for i, t in enumerate(a_final["stamp"])}
    pair_errors = {}
    for name in ("B0", "C20", "C50"):
        s = data[name]
        shared = sorted(set(a_map).intersection(map(int, s["stamp"])))
        diffs = [np.linalg.norm(s["p"][np.searchsorted(s["stamp"], t), :2] -
                                a_final["p"][a_map[t], :2]) for t in shared]
        pair_errors[name + "_vs_A_exact_header"] = {"shared_headers": len(shared), "xy_m": stats(diffs)}
        valid_grid = valid_a & np.isfinite(s["p"][:, 0])
        pair_errors[name + "_vs_A_100Hz"] = {"shared_100hz_samples": int(np.sum(valid_grid)),
            "xy_m": stats(np.linalg.norm(s["p"][valid_grid, :2] -
                       np.column_stack((a100p["x"][valid_grid], a100p["y"][valid_grid])), axis=1))}
        q = s["stamp"]
        ori_time = original["time"]
        inside = (q >= (ori_time[0]*1e9 + bag_start)) & (q <= (ori_time[-1]*1e9 + bag_start))
        t_orig = (q[inside] - bag_start) * 1e-9
        ox = np.interp(t_orig, ori_time, original["p"][:, 0])
        oy = np.interp(t_orig, ori_time, original["p"][:, 1])
        pair_errors[name + "_vs_recorded_production_EKF"] = {
            "common_samples": int(np.sum(inside)),
            "xy_difference_m": stats(np.hypot(s["p"][inside, 0]-ox, s["p"][inside, 1]-oy))}
    original_near = {}
    for lo, hi in events:
        mask = (original["time"] >= lo) & (original["time"] <= hi)
        if np.any(mask):
            dist = np.linalg.norm(original["p"][mask, :2] - np.array([-179., 423.]), axis=1)
            idx = np.flatnonzero(mask)[np.argmin(dist)]
            original_near[f"{lo:g}_{hi:g}"] = {"bag_header_s": float(original["time"][idx]),
                "xy": original["p"][idx, :2].tolist(), "distance_m": float(dist.min()),
                "speed_mps": float(np.linalg.norm(original["v"][idx]))}
    near = {}
    target = np.array([-179., 423.])
    for name, s in data.items():
        near[name] = {}
        for lo, hi in events:
            t = (s["stamp"] - bag_start) * 1e-9
            mask = (t >= lo) & (t <= hi)
            if not np.any(mask):
                continue
            idx = np.flatnonzero(mask)[np.argmin(np.linalg.norm(s["p"][mask, :2]-target, axis=1))]
            near[name][f"{lo:g}_{hi:g}"] = {"bag_header_s": float(t[idx]),
                "xy": s["p"][idx, :2].tolist(), "distance_m": float(np.linalg.norm(s["p"][idx, :2]-target)),
                "speed_mps": float(np.linalg.norm(s["v"][idx, :2]))}
    target_window_metrics = {}
    for name, s in data.items():
        target_window_metrics[name] = {}
        for lo, hi in events:
            t = (s["stamp"] - bag_start) * 1e-9
            keep = (t >= lo) & (t <= hi)
            if np.sum(keep) < 2:
                continue
            window = {k: s[k][keep] for k in ("stamp", "p", "yaw", "v")}
            _, target_window_metrics[name][f"{lo:g}_{hi:g}"] = motion_metrics(window)
    target_same = [r for r in same_rows if any(lo <= r[0] <= hi for lo, hi in events)]
    target_same_sorted = sorted(target_same, key=lambda r: r[3], reverse=True)
    target_pair_errors = {}
    for name in ("B0", "C20", "C50"):
        s = data[name]
        per_window = {}
        for lo, hi in events:
            st = (s["stamp"] - bag_start) * 1e-9
            keep = (st >= lo) & (st <= hi) & (st >= original["time"][0]) & (st <= original["time"][-1])
            tq = st[keep]
            ox = np.interp(tq, original["time"], original["p"][:, 0])
            oy = np.interp(tq, original["time"], original["p"][:, 1])
            per_window[f"{lo:g}_{hi:g}"] = {"samples": int(np.sum(keep)),
                "xy_difference_to_recorded_EKF_m": stats(np.hypot(s["p"][keep, 0]-ox,
                                                                     s["p"][keep, 1]-oy))}
        target_pair_errors[name] = per_window
    target_intervals = [(925.0, 945.0), (1125.0, 1145.0)]
    event_summary, top_events, event_rows = event_analysis(
        run / "event_trace.csv", bag_start, b0, target_intervals)
    with (out / "event_corrections_target.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["bag_event_time_s", "source", "reason", "event_class", "frontier_age_ms", "replayed",
                    "accepted", "forward_frontier_delta_m", "lateral_frontier_delta_m",
                    "yaw_only_lever_forward_m", "yaw_only_lever_lateral_m", "nis",
                    "innovation0", "innovation1", "innovation2", "innovation3", "innovation4", "innovation5"])
        w.writerows(event_rows)
    with (out / "event_top_lateral_corrections.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["abs_lateral_m", "bag_time_s", "source", "reason", "frontier_age_ms", "replayed",
                    "forward_m", "lateral_m", "yaw_only_lever_lateral_m", "nis", "accepted"])
        for row in top_events:
            w.writerow(row)
    with (out / "raw_A_same_header_corrections.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["bag_time_s", "stamp_ns", "rows_at_header", "xy_net_m", "forward_net_m",
                    "lateral_net_m", "yaw_net_rad"])
        w.writerows(same_rows)
    result = {"run": str(run), "window": events, "target_xy_map": [-179.0, 423.0],
        "bag_start_ns": bag_start, "streams": metric,
        "raw_A": {"messages": int(len(raw_a["stamp"])), "unique_headers": int(len(a_final["stamp"])),
            "repeated_header_events": int(len(raw_a["stamp"])-len(a_final["stamp"])),
            "descending_headers": raw_desc,
            "same_header_xy_net_m": stats(same[:, 3]) if len(same) else stats([]),
            "same_header_lateral_net_m": stats(np.abs(same[:, 5])) if len(same) else stats([])},
        "same_header_candidate_errors": pair_errors, "target_passes": near,
        "target_window_metrics": target_window_metrics,
        "target_candidate_vs_recorded_EKF": target_pair_errors,
        "raw_A_same_header_target": {"groups": len(target_same),
            "xy_net_m": stats([r[3] for r in target_same]),
            "lateral_net_m": stats([abs(r[5]) for r in target_same]),
            "max_event": target_same_sorted[0] if target_same_sorted else None},
        "recorded_original_EKF_target_passes": original_near,
        "source_event_frontier_delta": event_summary,
        "lever_arm_method": "planar yaw-only approximation: exact traced yaw delta plus earlier B0 yaw and configured xy lever; roll/pitch omitted. Delayed correction yaw interpolation is approximate.",
        "notes": ["Candidate streams are isolated and were not routed to NDT/Deskew/Observer.",
                  "Production EKF comparison is same-bag recorded output, not absolute truth.",
                  "Event deltas compare the old and new state at the committed frontier; delayed rows include replayed repropagation."]}
    (out / "summary_i7b.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    with (out / "metrics_i7b.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stream", "metric", "json_value"])
        for name, values in metric.items():
            for key, value in values.items(): w.writerow([name, key, json.dumps(value)])

    plot_windows = []
    for lo, hi in events:
        key = f"{lo:g}_{hi:g}"
        center = near["B0"][key]["bag_header_s"]
        plot_windows.append((center - 1.5, center + 1.5))
    fig, axes = plt.subplots(1, 2, figsize=(12, 6), constrained_layout=True)
    for ax, (lo, hi) in zip(axes, plot_windows):
        t = (a_final["stamp"] - bag_start) * 1e-9
        m = (t >= lo) & (t <= hi)
        ax.plot(a_final["p"][m, 0], a_final["p"][m, 1], label="A raw final/header", lw=.8)
        rawmask = ((raw_a["stamp"]-bag_start)*1e-9 >= lo) & ((raw_a["stamp"]-bag_start)*1e-9 <= hi)
        ax.scatter(raw_a["p"][rawmask, 0], raw_a["p"][rawmask, 1], s=2, alpha=.25, label="A raw events")
        ax.plot(a100["p"][(grid-bag_start >= lo*1e9) & (grid-bag_start <= hi*1e9), 0],
                a100["p"][(grid-bag_start >= lo*1e9) & (grid-bag_start <= hi*1e9), 1],
                "--", label="A @ 100Hz", lw=.8)
        for name, label in (("B0", "B0 posterior"), ("C20", "C20"), ("C50", "C50")):
            s = data[name]; st = (s["stamp"]-bag_start)*1e-9; m = (st >= lo) & (st <= hi)
            ax.plot(s["p"][m, 0], s["p"][m, 1], label=label, lw=.8)
        m = (original["time"] >= lo) & (original["time"] <= hi)
        ax.plot(original["p"][m, 0], original["p"][m, 1], label="recorded production EKF", lw=.8)
        ax.scatter([-179], [423], marker="x", color="black", s=45, label="target")
        ax.set_xlim(-204, -154); ax.set_ylim(398, 448); ax.set_aspect("equal")
        ax.grid(True, alpha=.25); ax.set_title(f"Loop10 {lo:.2f}–{hi:.2f}s")
        ax.set_xlabel("map X (m)"); ax.set_ylabel("map Y (m)")
    axes[1].legend(fontsize=7, loc="best")
    fig.suptitle("I7-B local trajectory comparison (same 50 m × 50 m scale)")
    fig.savefig(out / "target_local_xy_50m.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(12, 6), constrained_layout=True)
    for ax, (lo, hi) in zip(axes, events):
        for name, label, color in (("A_raw", "A raw final/header", "C0"),
                                   ("B0", "B0 posterior", "C2"),
                                   ("C20", "C20", "C3"), ("C50", "C50", "C4")):
            s = data[name]; st = (s["stamp"]-bag_start)*1e-9
            m = (st >= lo) & (st <= hi) & (np.abs(s["p"][:, 0]+179.0) <= 1.5) & \
                (np.abs(s["p"][:, 1]-423.0) <= 1.5)
            ax.plot(s["p"][m, 0], s["p"][m, 1], label=label, color=color, lw=.8)
        m = (original["time"] >= lo) & (original["time"] <= hi) & \
            (np.abs(original["p"][:, 0]+179.0) <= 1.5) & (np.abs(original["p"][:, 1]-423.0) <= 1.5)
        ax.plot(original["p"][m, 0], original["p"][m, 1], label="recorded production EKF", color="C5", lw=.8)
        ax.scatter([-179], [423], marker="x", color="black", s=30, label="target")
        ax.set_xlim(-180.5, -177.5); ax.set_ylim(421.5, 424.5); ax.set_aspect("equal")
        ax.grid(True, alpha=.25); ax.set_title(f"Loop10 {lo:.0f}–{hi:.0f}s, 3 m × 3 m")
        ax.set_xlabel("map X (m)"); ax.set_ylabel("map Y (m)")
    axes[1].legend(fontsize=7, loc="best")
    fig.suptitle("I7-B target pass close-up")
    fig.savefig(out / "target_local_xy_zoom3m.png", dpi=180)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(13, 5), constrained_layout=True)
    for name, label in (("B0", "B0"), ("C20", "C20"), ("C50", "C50")):
        s = data[name]; ts = (s["stamp"]-bag_start)*1e-9
        dt = np.diff(s["stamp"])*1e-9; dp = np.diff(s["p"][:, :2], axis=0)
        ym = s["yaw"][:-1] + .5*wrap(np.diff(s["yaw"]))
        lat = -dp[:, 0]*np.sin(ym)+dp[:, 1]*np.cos(ym)
        mids=(ts[:-1]+ts[1:])*.5; keep=np.zeros(len(mids),dtype=bool)
        for lo,hi in events: keep |= (mids>=lo)&(mids<=hi)
        ax.plot(mids[keep], lat[keep], label=label, lw=.65)
    ax.axhline(0,color="black",lw=.5); ax.set_xlabel("bag time (s)"); ax.set_ylabel("lateral step per Header (m)")
    ax.set_title("Candidate lateral increments in both target passes"); ax.grid(True,alpha=.25); ax.legend()
    fig.savefig(out / "target_lateral_steps.png", dpi=180); plt.close(fig)
    print(json.dumps({"summary": str(out / "summary_i7b.json"), "plots": [
        str(out / "target_local_xy_50m.png"), str(out / "target_local_xy_zoom3m.png"),
        str(out / "target_lateral_steps.png")],
        "target_passes": near}, indent=2))


if __name__ == "__main__":
    main()
