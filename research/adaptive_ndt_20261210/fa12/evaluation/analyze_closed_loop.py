#!/usr/bin/env python3
"""Compare FA11 fixed-observation transfer with FA12 causal Map-A/B closed loop."""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path

import numpy as np

FA11_EVAL = Path(__file__).resolve().parents[2] / "fa11" / "evaluation"
sys.path.insert(0, str(FA11_EVAL))
import summarize_transfer as transfer  # noqa: E402


def read_csv(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path, data):
    if not data:
        raise ValueError(f"refusing to write empty result: {path}")
    keys = list(dict.fromkeys(k for row in data for k in row))
    with Path(path).open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader(); w.writerows(data)


def err_summary(values):
    x = np.asarray(values, dtype=float)
    if not x.size or not np.isfinite(x).all():
        return {"n": int(x.size), "status": "NO_VALID_DATA"}
    return {"n": int(x.size), "rmse": float(np.sqrt(np.mean(x*x))),
            "signed_mean": float(np.mean(x)), "abs_p50": float(np.percentile(np.abs(x), 50)),
            "abs_p95": float(np.percentile(np.abs(x), 95)),
            "abs_p99": float(np.percentile(np.abs(x), 99)),
            "abs_max": float(np.max(np.abs(x)))}


def summarize(data):
    return {name: err_summary([float(r[key]) for r in data]) for name, key in
            (("xy", "err_xy_m"), ("lateral", "err_lateral_m"),
             ("longitudinal", "err_longitudinal_m"), ("yaw_deg", "err_yaw_deg"))}


def state_error_rows(path, gt, route, t0, t1, arm, target_headers=None):
    imu_in_base = np.asarray([1.465, -0.172, 0.353], dtype=float)
    states = transfer.state_rows(Path(path))
    if target_headers is None:
        selected = [s for s in states if t0 <= int(s["t"]) <= t1]
        annotations = transfer.annotate(selected, gt, imu_in_base, route, t0)
        return [{"arm": arm, "state_interpolated": False, "state_interpolation_bracket_ns": 0, **r}
                for r in annotations]
    annotations = []
    for target in target_headers:
        if not t0 <= target <= t1:
            continue
        state = transfer.interpolate_state(states, target)
        exact = any(int(s["t"]) == target for s in states)
        row = transfer.annotate([state], gt, imu_in_base, route, t0)[0]
        annotations.append({"arm": arm, "state_interpolated": not exact,
                            "state_interpolation_bracket_ns": int(state.get("bracket_ns", 0)), **row})
    return annotations


def epoch_by_header(path):
    pat = re.compile(r"FA12_NDT_OUTPUT map_epoch=(\d+) header_ns=(\d+)")
    out = {}
    for line in Path(path).open(errors="replace"):
        m = pat.search(line)
        if m:
            t, epoch = int(m.group(2)), int(m.group(1))
            if t in out and out[t] != epoch:
                raise ValueError(f"duplicate NDT Header has different map epoch: {t}")
            out[t] = epoch
    return out


def lidar_event_rows(event_path, stack_path, gt, route, arm):
    epochs = epoch_by_header(stack_path)
    route_headers = np.asarray([int(r["header_ns"]) for r in route], dtype=np.int64)
    out = []
    for r in read_csv(event_path):
        if r["source"] != "LIDAR":
            continue
        t = int(r["event_stamp_ns"])
        p = np.asarray([float(r[f"m{i}"]) for i in range(3)])
        # event_trace m3 is Eigen's branch-sensitive Euler extraction from
        # R_base, not a stable yaw representation. Preserve only as diagnostic.
        yaw_euler_diagnostic = float(r["m3"])
        pg, qg = transfer.gt_at(t, gt)
        ew = p - pg
        eb = transfer.qrot(qg).T @ ew
        i = int(np.searchsorted(route_headers, t, side="left"))
        i = min(max(i, 0), len(route)-1)
        if i and t-route_headers[i-1] < route_headers[i]-t:
            i -= 1
        rr = route[i]
        out.append({"arm": arm, "event_header_ns": t, "observation_id": r["observation_id"],
                    "map_epoch": epochs.get(t, -1), "map_epoch_header_matched": t in epochs,
                    "accepted": r["accepted"], "reason": r["reason"],
                    "measurement_fused": r["measurement_fused"],
                    "measurement_reason": r["measurement_reason"], "nis": r["nis"],
                    "innovation_xyz_m": ";".join(r[f"innovation{k}"] for k in range(3)),
                    "innovation_ypr": ";".join(r[f"innovation{k}"] for k in range(3,6)),
                    "frontier_before_ns": r["frontier_before_ns"],
                    "frontier_after_ns": r["frontier_after_ns"],
                    "frontier_age_ms": r["frontier_age_ms"],
                    "frontier_delta_xyz_m": ";".join(r[k] for k in ("dx", "dy", "dz")),
                    "match_x": p[0], "match_y": p[1], "match_z": p[2],
                    "measurement_yaw_euler_diagnostic_rad": yaw_euler_diagnostic,
                    "err_xy_m": float(np.linalg.norm(ew[:2])), "err_lateral_m": float(eb[1]),
                    "err_longitudinal_m": float(eb[0]),
                    "err_yaw_deg": "",
                    "speed_mps": rr.get("speed_mps", ""), "curvature_inv_m": rr.get("curvature_inv_m", "")})
    return out


def metric_rows(data):
    out = []
    for arm in sorted({r["arm"] for r in data}):
        selected = [r for r in data if r["arm"] == arm]
        groups = {"all": selected}
        for col in ("phase", "scene", "segment_50m"):
            for value in sorted({r[col] for r in selected}):
                groups[f"{col}={value}"] = [r for r in selected if r[col] == value]
        for group, subset in groups.items():
            for metric, stats in summarize(subset).items():
                out.append({"arm": arm, "group": group, "metric": metric, **stats})
    return out


def event_diagnostics(rows):
    out = {}
    for arm in sorted({r["arm"] for r in rows}):
        subset = [r for r in rows if r["arm"] == arm]
        by_epoch = {}
        for epoch in sorted({int(r["map_epoch"]) for r in subset}):
            e = [r for r in subset if int(r["map_epoch"]) == epoch]
            norms = []
            yaw_norms = []
            nis = []
            frontier_xy = []
            for r in e:
                try:
                    iv = np.asarray([float(r[f"innovation_xyz_m"].split(";")[k]) for k in range(3)])
                    norms.append(float(np.linalg.norm(iv)))
                    ivr = np.asarray([float(v) for v in r["innovation_ypr"].split(";")])
                    yaw_norms.append(float(np.linalg.norm(ivr)))
                    nis.append(float(r["nis"]))
                    d = np.asarray([float(v) for v in r["frontier_delta_xyz_m"].split(";")[:2]])
                    frontier_xy.append(float(np.linalg.norm(d)))
                except (ValueError, IndexError):
                    continue
            def q(v):
                return {"n": len(v), "p50": float(np.percentile(v, 50)),
                        "p95": float(np.percentile(v, 95)), "max": float(np.max(v))} if v else {"n": 0}
            by_epoch[str(epoch)] = {
                "lidar_events": len(e),
                "accepted": sum(r["accepted"] == "1" for r in e),
                "measurement_fused": sum(r["measurement_fused"] == "1" for r in e),
                "innovation_position_norm_m": q(norms),
                "innovation_orientation_vector_norm_rad": q(yaw_norms),
                "nis": q(nis), "frontier_xy_correction_norm_m": q(frontier_xy),
                "stable_match_yaw_available": False,
                "yaw_limitation": "event_trace m3 is branch-sensitive Euler extraction, not a valid match yaw"
            }
        out[arm] = by_epoch
    return out


def fixed_live_header_audit(fixed_rows, live_header_sets):
    tcol = "header_ns" if "header_ns" in fixed_rows[0] else "state_header_ns"
    fixed = {int(r[tcol]): r for r in fixed_rows}
    result = {"fixed_header_count": len(fixed), "arms": {}}
    for arm, headers in live_header_sets.items():
        live = set(headers)
        offsets = []
        for t in fixed:
            if live:
                nearest = min(live, key=lambda x: abs(x-t))
                offsets.append(nearest-t)
        result["arms"][arm] = {
            "live_ndt_header_count": len(live),
            "exact_header_intersection": len(set(fixed) & live),
            "fixed_headers_without_exact_live_match": len(set(fixed)-live),
            "nearest_live_minus_fixed_header_offset_ms": {
                "p50_signed": float(np.median(offsets)/1e6) if offsets else None,
                "p50_abs": float(np.median(np.abs(offsets))/1e6) if offsets else None,
                "p95_abs": float(np.percentile(np.abs(offsets),95)/1e6) if offsets else None,
                "max_abs": float(np.max(np.abs(offsets))/1e6) if offsets else None,
            },
            "interpretation": "nearest-time offset is descriptive; it does not establish observation identity"
        }
    return result


def plot_results(outdir, state_data, fixed, t0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import Normalize
    colors = {"closed_loop_MapA": "#1f77b4", "closed_loop_MapB": "#d62728"}
    fig, axes = plt.subplots(3, 1, figsize=(13, 10), sharex=True)
    for arm, color in colors.items():
        subset = sorted((r for r in state_data if r["arm"] == arm), key=lambda r: int(r["state_header_ns"]))
        x = [(int(r["state_header_ns"])-t0)*1e-9 for r in subset]
        for ax, key in zip(axes, ("err_lateral_m", "err_longitudinal_m", "err_yaw_deg")):
            ax.plot(x, [float(r[key]) for r in subset], label=arm, color=color, lw=.8)
    if fixed:
        x = [(int(r["state_header_ns"])-t0)*1e-9 for r in fixed]
        for ax, key_a, key_b in zip(axes,
                ("F1_err_lateral_m", "F1_err_longitudinal_m", "F1_err_yaw_deg"),
                ("F2_err_lateral_m", "F2_err_longitudinal_m", "F2_err_yaw_deg")):
            ax.plot(x, [float(r[key_a]) for r in fixed], label="fixed-observation Map-A", color="#72b7b2", lw=.8)
            ax.plot(x, [float(r[key_b]) for r in fixed], label="fixed-observation Map-B", color="#ff9da6", lw=.8)
    for ax, label in zip(axes, ("Lateral error (m)", "Longitudinal error (m)", "Yaw error (deg)")):
        ax.axhline(0, color="black", lw=.6); ax.set_ylabel(label); ax.grid(alpha=.2); ax.legend(ncol=2, fontsize=8)
    axes[-1].set_xlabel("Seconds from validation start")
    fig.tight_layout(); fig.savefig(outdir/"closed_loop_error_time_series.png", dpi=160); plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(14, 6), sharex=True, sharey=True)
    norm = Normalize(vmin=-.5, vmax=.5)
    scatter = None
    for ax, arm in zip(axes, colors):
        subset = [r for r in state_data if r["arm"] == arm]
        xy = np.asarray([[float(r["px_base"]), float(r["py_base"])] for r in subset])
        lateral = np.asarray([float(r["err_lateral_m"]) for r in subset])
        scatter = ax.scatter(xy[:,0], xy[:,1], c=lateral, cmap="coolwarm", norm=norm, s=4)
        ax.set_title(arm); ax.set_aspect("equal", adjustable="box"); ax.set_xlabel("Map X (m)"); ax.grid(alpha=.15)
    axes[0].set_ylabel("Map Y (m)")
    fig.colorbar(scatter, ax=axes, location="right", label="Signed lateral error (m)", shrink=.85)
    fig.suptitle("Closed-loop lateral error: common color normalization ±0.5 m")
    fig.subplots_adjust(right=.88, wspace=.04, top=.90)
    fig.savefig(outdir/"closed_loop_shared_scale_heatmap.png", dpi=160); plt.close(fig)

    high = [r for r in state_data if r["scene"] == "high_speed_bend"]
    segments = sorted({int(r["segment_50m"]) for r in high})
    if segments:
        fig, ax = plt.subplots(figsize=(13, 5))
        width = .38
        for offset, arm, color in ((-.19, "closed_loop_MapA", colors["closed_loop_MapA"]),
                                   (.19, "closed_loop_MapB", colors["closed_loop_MapB"])):
            med = []
            for seg in segments:
                values = [abs(float(r["err_lateral_m"])) for r in high
                          if r["arm"] == arm and int(r["segment_50m"]) == seg]
                med.append(float(np.median(values)) if values else np.nan)
            ax.bar(np.arange(len(segments))+offset, med, width=width, label=arm, color=color)
        ax.set_xticks(np.arange(len(segments)), [str(s) for s in segments])
        ax.set_xlabel("50 m physical segment ID (contains high-speed-bend samples)")
        ax.set_ylabel("Median absolute lateral error (m)")
        ax.grid(axis="y", alpha=.2); ax.legend()
        fig.tight_layout(); fig.savefig(outdir/"high_speed_bend_segments.png", dpi=160); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    for name in ("gt", "route", "map-a-state", "map-a-event", "map-a-log", "map-b-state", "map-b-event", "map-b-log", "fixed-pair", "frontend-pair", "out"):
        ap.add_argument(f"--{name}", type=Path, required=True)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    gt = transfer.load_gt(a.gt)
    route_all = read_csv(a.route)
    # FA8's route index is a geometric route lookup for several estimate
    # methods, not an ESKF-only table. Keep one deterministic row per Header.
    route_by_header = {}
    for r in route_all:
        tcol = "header_ns" if "header_ns" in r else "state_header_ns"
        rr = dict(r)
        rr["header_ns"] = r[tcol]
        route_by_header.setdefault(int(r[tcol]), rr)
    route = [route_by_header[t] for t in sorted(route_by_header)]
    if len(route) < 2: raise ValueError("route index lacks usable unique Header rows")
    fixed = read_csv(a.fixed_pair)
    frontend = read_csv(a.frontend_pair)
    if not fixed or not frontend: raise ValueError("FA11 paired fixed-observation inputs are empty")
    f_headers = [int(r["state_header_ns"]) for r in fixed]
    if len(set(f_headers)) != len(f_headers): raise ValueError("duplicate FA11 state Header")
    t0, t1 = min(f_headers), max(f_headers)
    state_data, state_native, event_data = [], [], []
    map_a_states = transfer.state_rows(a.map_a_state)
    map_b_states = transfer.state_rows(a.map_b_state)
    target_headers = [int(s["t"]) for s in map_a_states if t0 <= int(s["t"]) <= t1
                      and map_b_states[0]["t"] <= int(s["t"]) <= map_b_states[-1]["t"]]
    if not target_headers:
        raise ValueError("closed-loop estimates do not overlap on a true Header grid")
    for arm, sp, ep, lp in (("closed_loop_MapA", a.map_a_state, a.map_a_event, a.map_a_log),
                            ("closed_loop_MapB", a.map_b_state, a.map_b_event, a.map_b_log)):
        state_native += state_error_rows(sp, gt, route, t0, t1, arm)
        state_data += state_error_rows(sp, gt, route, t0, t1, arm, target_headers)
        event_data += lidar_event_rows(ep, lp, gt, route, arm)
    state_maps = {arm: {int(r["state_header_ns"]): r for r in state_data if r["arm"] == arm}
                  for arm in ("closed_loop_MapA", "closed_loop_MapB")}
    common = sorted(set(state_maps["closed_loop_MapA"]) & set(state_maps["closed_loop_MapB"]))
    if not common: raise ValueError("no common Map-A/Map-B true Estimate Headers")
    paired = []
    for t in common:
        x, y = state_maps["closed_loop_MapA"][t], state_maps["closed_loop_MapB"][t]
        paired.append({"state_header_ns": t, "MapA_lateral_signed_m": x["err_lateral_m"],
                       "MapB_lateral_signed_m": y["err_lateral_m"],
                       "MapA_lateral_abs_m": abs(float(x["err_lateral_m"])),
                       "MapB_lateral_abs_m": abs(float(y["err_lateral_m"])),
                       "lateral_abs_gain_MapA_minus_MapB_m": abs(float(x["err_lateral_m"]))-abs(float(y["err_lateral_m"])),
                       "MapA_xy_m": x["err_xy_m"], "MapB_xy_m": y["err_xy_m"],
                       "xy_gain_MapA_minus_MapB_m": float(x["err_xy_m"])-float(y["err_xy_m"]),
                       "MapA_yaw_abs_deg": abs(float(x["err_yaw_deg"])),
                       "MapB_yaw_abs_deg": abs(float(y["err_yaw_deg"])),
                       "yaw_abs_gain_MapA_minus_MapB_deg": abs(float(x["err_yaw_deg"]))-abs(float(y["err_yaw_deg"]))})
    write_csv(a.out/"closed_loop_state_errors.csv", state_data)
    write_csv(a.out/"closed_loop_native_estimate_headers.csv", state_native)
    write_csv(a.out/"closed_loop_lidar_events.csv", event_data)
    write_csv(a.out/"closed_loop_paired_headers.csv", paired)
    write_csv(a.out/"closed_loop_metrics.csv", metric_rows(state_data))
    fixed_metrics=[]
    for arm, stem in (("fixed_F1_MapA","F1"),("fixed_F2_MapB","F2")):
        for group in ("all","high_speed_bend","high_speed_straight","ordinary_or_stationary"):
            subset=[r for r in fixed if group=="all" or r["scene"]==group]
            if subset:
                for metric,col in (("xy","xy_m"),("lateral","lateral_m"),("longitudinal","longitudinal_m"),("yaw_deg","yaw_deg")):
                    fixed_metrics.append({"arm":arm,"group":group,**err_summary([float(r[f"{stem}_err_{col}"]) for r in subset])})
    write_csv(a.out/"fixed_observation_metrics.csv",fixed_metrics)
    epoch_counts={arm:dict(Counter(r["map_epoch"] for r in event_data if r["arm"]==arm)) for arm in state_maps}
    epoch_matches={arm:sum(bool(r["map_epoch_header_matched"]) for r in event_data if r["arm"]==arm) for arm in state_maps}
    live_headers = {
        "MapA": set(epoch_by_header(a.map_a_log)),
        "MapB": set(epoch_by_header(a.map_b_log)),
    }
    header_audit = fixed_live_header_audit(frontend, live_headers)
    b_epochs = epoch_by_header(a.map_b_log)
    switch_result_path = a.map_b_event.with_name("result.json")
    switch_result = json.loads(switch_result_path.read_text())
    map_switch_target_ns = int(switch_result["map_switch"]["target_clock_ns"])
    map_switch_observed_ns = int(switch_result["map_switch"]["observed_clock_ns"])
    first_epoch1_output_ns = min(t for t, epoch in b_epochs.items() if epoch == 1)
    map_switch_header_ns = map_switch_target_ns
    validation_event_rows = [r for r in event_data if
        (r["arm"] == "closed_loop_MapA" and int(r["event_header_ns"]) >= map_switch_header_ns) or
        (r["arm"] == "closed_loop_MapB" and int(r["map_epoch"]) == 1 and
         int(r["event_header_ns"]) >= map_switch_header_ns)]
    raw_a_headers = {int(s["t"]) for s in map_a_states if t0 <= int(s["t"]) <= t1}
    raw_b_headers = {int(s["t"]) for s in map_b_states if t0 <= int(s["t"]) <= t1}
    raw_state_header_audit = {
        "MapA_raw_state_headers": len(raw_a_headers),
        "MapB_raw_state_headers": len(raw_b_headers),
        "exact_common_raw_state_headers": len(raw_a_headers & raw_b_headers),
        "MapA_only_raw_headers": len(raw_a_headers-raw_b_headers),
        "MapB_only_raw_headers": len(raw_b_headers-raw_a_headers),
        "MapB_interpolation_used_for_paired_grid": len(common)-len(raw_a_headers & raw_b_headers),
    }
    (a.out/"raw_state_header_audit.json").write_text(json.dumps(raw_state_header_audit,indent=2)+"\n")
    (a.out/"fixed_vs_live_header_audit.json").write_text(json.dumps(header_audit,indent=2)+"\n")
    gain={"lateral_abs_gain_median_m":float(np.median([r["lateral_abs_gain_MapA_minus_MapB_m"] for r in paired])),
          "xy_gain_median_m":float(np.median([r["xy_gain_MapA_minus_MapB_m"] for r in paired])),
          "yaw_abs_gain_median_deg":float(np.median([r["yaw_abs_gain_MapA_minus_MapB_deg"] for r in paired])),
          "MapA_xy_rmse_m":summarize([state_maps["closed_loop_MapA"][t] for t in common])["xy"]["rmse"],
          "MapB_xy_rmse_m":summarize([state_maps["closed_loop_MapB"][t] for t in common])["xy"]["rmse"]}
    frontend_metrics=[]
    for arm,stem in (("NDT_MapA","MapA"),("NDT_MapB","MapB")):
        for metric,col in (("xy","err_xy_m"),("lateral","err_lateral_m"),
                           ("longitudinal","err_longitudinal_m"),("yaw_deg","err_yaw_deg")):
            frontend_metrics.append({"arm":arm,"metric":metric,
                **err_summary([float(r[f"{stem}_{col}"]) for r in frontend])})
    transfer_metrics=[]
    for arm,source in (("NDT_MapA",frontend_metrics[:4]),("NDT_MapB",frontend_metrics[4:]),
                       ("fixed_F1_MapA",[r for r in fixed_metrics if r["arm"]=="fixed_F1_MapA" and r["group"]=="all"]),
                       ("fixed_F2_MapB",[r for r in fixed_metrics if r["arm"]=="fixed_F2_MapB" and r["group"]=="all"]),
                       ("closed_loop_MapA",[r for r in metric_rows(state_data) if r["arm"]=="closed_loop_MapA" and r["group"]=="all"]),
                       ("closed_loop_MapB",[r for r in metric_rows(state_data) if r["arm"]=="closed_loop_MapB" and r["group"]=="all"])):
        for row in source:
            transfer_metrics.append({"arm":arm,"metric":row.get("metric",row.get("group")),**row})
    write_csv(a.out/"frontend_match_metrics.csv",frontend_metrics)
    write_csv(a.out/"fixed_vs_closed_loop_summary.csv",transfer_metrics)
    summary={"validation_start_header_ns":t0,"validation_end_header_ns":t1,
             "closed_loop_state_headers":{"MapA":len(state_maps["closed_loop_MapA"]),"MapB":len(state_maps["closed_loop_MapB"]),"common":len(common)},
             "paired_estimate_header_grid":"Map-A actual Estimate Headers; Map-B interpolated only between its own actual Estimate Headers",
             "map_b_interpolation_bracket_ns":{"p50":float(np.percentile([r["state_interpolation_bracket_ns"] for r in state_data if r["arm"]=="closed_loop_MapB"],50)),
                 "p95":float(np.percentile([r["state_interpolation_bracket_ns"] for r in state_data if r["arm"]=="closed_loop_MapB"],95)),
                 "max":int(max(r["state_interpolation_bracket_ns"] for r in state_data if r["arm"]=="closed_loop_MapB"))},
             "map_epoch_event_counts":epoch_counts,"map_epoch_log_header_matches":epoch_matches,
             "lidar_event_diagnostics": event_diagnostics(event_data),
             "map_switch_header_ns": map_switch_header_ns,
             "map_switch_timing_audit": {
                 "target_clock_ns": map_switch_target_ns,
                 "observed_clock_ns": map_switch_observed_ns,
                 "clock_lateness_ms": (map_switch_observed_ns-map_switch_target_ns)/1e6,
                 "first_epoch1_ndt_output_header_ns": first_epoch1_output_ns,
                 "first_epoch1_output_minus_target_ms": (first_epoch1_output_ns-map_switch_target_ns)/1e6,
                 "pre_target_epoch1_outputs": sum(t < map_switch_target_ns and epoch == 1 for t, epoch in b_epochs.items()),
                 "interpretation": "transition-boundary output may belong to a pre-switch sensor scan; retain and report, do not silently discard"
             },
             "validation_lidar_event_diagnostics": event_diagnostics(validation_event_rows),
             "fixed_vs_live_header_audit": header_audit,
             "raw_state_header_audit": raw_state_header_audit,
             "frontend_match_metrics":frontend_metrics,
             "closed_loop_metrics":metric_rows(state_data),"fixed_observation_metrics":fixed_metrics,
             "closed_loop_paired_gain":gain}
    (a.out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    plot_results(a.out,state_data,fixed,t0)
    print(json.dumps(gain,indent=2))


if __name__ == "__main__": main()
