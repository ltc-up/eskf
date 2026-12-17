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
    load_gt, gt_at, qrot, qyaw, wrap,
)

LEVER = np.array([1.465, -0.172, 0.353])
GATE = 1796629460668958976
END = 1796629540669686016


def read_csv(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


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
    yaw = qyaw(gq) + math.radians(float(row["err_yaw_deg"]))
    d = np.array([float(row["x"])-gp[0], float(row["y"])-gp[1]])
    return {"xy": float(np.linalg.norm(d)),
            "longitudinal": float(d[0]*math.cos(yaw)+d[1]*math.sin(yaw)),
            "lateral": float(-d[0]*math.sin(yaw)+d[1]*math.cos(yaw)),
            "yaw_deg": float(row["err_yaw_deg"])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--archive", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--fa11-segments", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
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
        yaw0=yaw_gt+math.radians(float(a0["err_yaw_deg"])); yaw1=yaw_gt+math.radians(float(a1["err_yaw_deg"]))
        yaw=yaw0+u*wrap(yaw1-yaw0)
        matchp=np.array([float(m["x"]),float(m["y"])])
        def err(pose,angle):
            d=pose-gp[:2]; return (float(np.linalg.norm(d)),float(d[0]*math.cos(angle)+d[1]*math.sin(angle)),float(-d[0]*math.sin(angle)+d[1]*math.cos(angle)))
        me=err(matchp,yaw_gt+math.radians(float(m["err_yaw_deg"]))); ee=err(p,yaw)
        pair_rows.append({"header_ns":t,"bracket_width_ms":gap/1e6,"interpolation_fraction":u,
          "scene":m["scene"],"match_xy_error_m":me[0],"estimate_xy_error_m":ee[0],"xy_abs_gain_m":me[0]-ee[0],
          "match_lateral_error_m":me[2],"estimate_lateral_error_m":ee[2],"lateral_abs_gain_m":abs(me[2])-abs(ee[2]),
          "match_longitudinal_error_m":me[1],"estimate_longitudinal_error_m":ee[1],"yaw_match_deg":float(m["err_yaw_deg"]),
          "yaw_estimate_deg":float((1-u)*float(a0["err_yaw_deg"])+u*float(a1["err_yaw_deg"]))})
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
    seeds=[r for r in read_csv(run/"seed_trace.csv") if GATE-30_000_000<=int(r["state_header_ns"])<=END]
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
    all_events=[r for r in read_csv(run/"event_trace.csv") if GATE<=int(r["event_stamp_ns"])<=END]
    events=[r for r in all_events if r["source"]=="LIDAR"]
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
           "before_frontier_xy_sq_error_m2":b2,"after_frontier_xy_sq_error_m2":a2,"G_frontier_m2":b2-a2,"D_since_previous_lidar_m2":d_prev,
           "before_x_error_m":bx,"before_y_error_m":by,"after_x_error_m":ax,"after_y_error_m":ay,
           "frontier_time_delta_ms":(ta-tb)/1e6,"revised_decisions":r["revised_decisions"]})
    write_csv(a.out/"lidar_frontier_error_effect.csv",event_rows)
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
      "lidar_frontier_effect":{"n":len(event_rows),"positive_G":len(improvements),"negative_G":len(worsened),"zero_G":len(event_rows)-len(improvements)-len(worsened),
        "G_sum_m2":float(sum(float(r["G_frontier_m2"]) for r in event_rows)),"G_median_m2":float(np.median([float(r["G_frontier_m2"]) for r in event_rows])),
        "frontier_xy_sq_error_before_m2":stats([r["before_frontier_xy_sq_error_m2"] for r in event_rows]),"frontier_xy_sq_error_after_m2":stats([r["after_frontier_xy_sq_error_m2"] for r in event_rows]),
        "D_inter_lidar":{"n":len(event_rows)-1,"positive":sum(float(r["D_since_previous_lidar_m2"])>0 for r in event_rows[1:]),"negative":sum(float(r["D_since_previous_lidar_m2"])<0 for r in event_rows[1:]),"sum_m2":float(sum(float(r["D_since_previous_lidar_m2"]) for r in event_rows[1:])),"median_m2":float(np.median([float(r["D_since_previous_lidar_m2"]) for r in event_rows[1:]]))},
        "lag_ms":stats([r["frontier_age_ms"] for r in event_rows]),"limitations":"G compares delayed-update current frontier before/after; before and after frontier Headers are identical in all 798 rows, but this is not scan-time prior/posterior. D compares successive LiDAR frontiers at successive times and includes IMU propagation plus Kistler/other updates; per-event revisions are not surfaced here. Same IMU reference point from GT lever arm."},
      "fa11_recurrence":{"fa11_pure_bend_50m_segments_worsened_lateral_ge_5cm":prior_bad,
        "fa12r3_same_segment_rows":[r for r in seg_rows if r["segment_50m"] in prior_bad]},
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
