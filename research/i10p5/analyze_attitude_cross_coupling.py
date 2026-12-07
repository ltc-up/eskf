#!/usr/bin/env python3
"""Offline S1-Close analysis of NDT yaw cross-response and ESKF K r decomposition."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def rows(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def vec(text, n):
    a = np.fromstring(text or "", sep=" ")
    return a if a.size == n else None


def mat(text, r, c):
    a = np.fromstring(text or "", sep=" ")
    return a.reshape(r, c) if a.size == r * c else None


def write_csv(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not data:
        path.write_text("\n")
        return
    fields = list(dict.fromkeys(k for row in data for k in row))
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(data)


def percentile(x, p):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.percentile(x, p)) if x.size else float("nan")


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def quat_matrix(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def skew(v):
    x, y, z = np.asarray(v, dtype=float)
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def so3_exp(v):
    theta = float(np.linalg.norm(v))
    if theta < 1e-12:
        return np.eye(3) + skew(v)
    k = skew(v / theta)
    return np.eye(3) + math.sin(theta)*k + (1-math.cos(theta))*(k@k)


def so3_log(R):
    c = float(np.clip((np.trace(R)-1)*0.5, -1, 1))
    theta = math.acos(c)
    if theta < 1e-10:
        return np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]])*0.5
    return theta/(2*math.sin(theta))*np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def interp_xy(series, stamps, t):
    i = int(np.searchsorted(stamps, t))
    if i == 0 or i == len(series):
        return None
    a, b = series[i-1], series[i]
    ta, tb = int(a["header_ns"]), int(b["header_ns"])
    if tb <= ta or tb-ta > 100_000_000:
        return None
    f = (t-ta)/(tb-ta)
    return np.array([float(a["production_x"])+f*(float(b["production_x"])-float(a["production_x"])),
                     float(a["production_y"])+f*(float(b["production_y"])-float(a["production_y"]))])


def frontend_analysis(args, out):
    seeds = {r["physical_frame_id"]: r for r in rows(args.seed_inputs)}
    summaries = []
    response_rows = []
    for frame in ("22718", "23166", "41388"):
        folder = args.p2_dir / f"sensitivity_{frame}"
        manifest = json.loads((folder/"manifest.json").read_text())
        case_by_stamp = {int(c["stamp_ns"]): c for c in manifest["cases"] if c.get("physical_frame_id") == frame}
        profiles = []
        for candidate in (folder/"profile").glob("lidar_ndt_runtime_profiling_*.csv"):
            data = rows(candidate)
            if data:
                profiles.append((candidate, data))
        if len(profiles) != 1:
            raise RuntimeError(f"expected one nonempty profile for {frame}, got {[x[0] for x in profiles]}")
        profile = {int(r["sensor_stamp_ns"]): r for r in profiles[0][1]}
        base_case = next(c for c in case_by_stamp.values() if c.get("perturb_case") == "zero")
        base = profile[int(base_case["stamp_ns"])]
        tangent = np.array([float(seeds[frame]["production_tangent_x"]),
                            float(seeds[frame]["production_tangent_y"])])
        tangent /= np.linalg.norm(tangent)
        lateral = np.array([-tangent[1], tangent[0]])
        p0 = np.array([float(base[k]) for k in ("ndt_x", "ndt_y", "ndt_z")])
        R0 = rpy_matrix(*(float(base[k]) for k in ("ndt_roll", "ndt_pitch", "ndt_yaw")))
        response = {}
        for hdeg in (0.25, 0.5):
            pair = {}
            for sign in ("plus", "minus"):
                case_name = f"yaw_{sign}_{hdeg:g}"
                case = next(c for c in case_by_stamp.values() if c.get("perturb_case") == case_name)
                row = profile[int(case["stamp_ns"])]
                po = np.array([float(row[k]) for k in ("ndt_x", "ndt_y", "ndt_z")])
                Ro = rpy_matrix(*(float(row[k]) for k in ("ndt_roll", "ndt_pitch", "ndt_yaw")))
                dp = po-p0
                dmaptheta = so3_log(Ro @ R0.T)
                # Extract actual left/map yaw seed perturbation from the case rotation.
                S = np.asarray(case["seed"], dtype=float)[:3, :3]
                Sb = np.asarray(base_case["seed"], dtype=float)[:3, :3]
                dseed_map = so3_log(S @ Sb.T)
                pair[sign] = {"p": po, "dp": dp, "dtheta": dmaptheta, "seed_theta": dseed_map,
                              "converged": int(row["converged"]), "reason": row["exit_reason"],
                              "iterations": int(row["iterations"])}
                response_rows.append({"frame_id":frame,"input_yaw_halfstep_deg":hdeg,"sign":sign,
                    "input_seed_map_yaw_delta_rad":float(dseed_map[2]),
                    "output_delta_long_m":float(dp[:2]@tangent),
                    "output_delta_lateral_m":float(dp[:2]@lateral),"output_delta_z_m":float(dp[2]),
                    "output_delta_map_rotation_x_rad":float(dmaptheta[0]),
                    "output_delta_map_rotation_y_rad":float(dmaptheta[1]),
                    "output_delta_map_rotation_z_rad":float(dmaptheta[2]),
                    "output_delta_rotation_norm_rad":float(np.linalg.norm(dmaptheta)),
                    "converged":int(row["converged"]),"exit_reason":row["exit_reason"],
                    "iterations":int(row["iterations"])})
            yp = np.r_[pair["plus"]["p"][:2] @ tangent, pair["plus"]["p"][:2] @ lateral,
                       pair["plus"]["p"][2], pair["plus"]["dtheta"]]
            ym = np.r_[pair["minus"]["p"][:2] @ tangent, pair["minus"]["p"][:2] @ lateral,
                       pair["minus"]["p"][2], pair["minus"]["dtheta"]]
            y0 = np.r_[p0[:2] @ tangent, p0[:2] @ lateral, p0[2], np.zeros(3)]
            h = math.radians(hdeg)
            deriv = (yp-ym)/(2*h)
            even = ((yp+ym)*0.5-y0)
            response[hdeg] = {"deriv": deriv, "even": even, "pair": pair, "h": h}
            summaries.append({"frame_id": frame, "input_yaw_halfstep_deg": hdeg,
                "seed_yaw_plus_rad": float(pair["plus"]["seed_theta"][2]),
                "seed_yaw_minus_rad": float(pair["minus"]["seed_theta"][2]),
                "seed_yaw_pair_span_rad": float(pair["plus"]["seed_theta"][2]-pair["minus"]["seed_theta"][2]),
                "d_output_long_d_seed_yaw_m_per_rad": float(deriv[0]),
                "d_output_lateral_d_seed_yaw_m_per_rad": float(deriv[1]),
                "d_output_z_d_seed_yaw_m_per_rad": float(deriv[2]),
                "d_output_map_rotvec_x_d_seed_yaw": float(deriv[3]),
                "d_output_map_rotvec_y_d_seed_yaw": float(deriv[4]),
                "d_output_map_rotvec_z_d_seed_yaw": float(deriv[5]),
                "even_long_m": float(even[0]), "even_lateral_m": float(even[1]),
                "even_z_m": float(even[2]), "even_rotation_norm_rad": float(np.linalg.norm(even[3:])),
                "plus_converged": pair["plus"]["converged"], "minus_converged": pair["minus"]["converged"],
                "plus_exit": pair["plus"]["reason"], "minus_exit": pair["minus"]["reason"],
                "plus_iterations": pair["plus"]["iterations"], "minus_iterations": pair["minus"]["iterations"]})
    # Add pre-existing GICP local derivatives without rerunning either matcher.
    for backend, path in (("small_gicp", args.g1_matrix), ("far_cuda_gicp", args.g2_matrix)):
        lookup = {(r["physical_frame_id"], r["input_axis"]): r for r in rows(path)}
        for r in summaries:
            if r["input_yaw_halfstep_deg"] == 0.5:
                g = lookup.get((r["frame_id"], "yaw"), {})
                r[f"{backend}_d_long_m_per_rad"] = g.get("d_out_long_d_in", "")
                r[f"{backend}_d_lateral_m_per_rad"] = g.get("d_out_lateral_d_in", "")
                r[f"{backend}_d_yaw_rad_per_rad"] = g.get("d_out_yaw_rad_d_in", "")
                r[f"{backend}_pair_converged"] = g.get("central_pair_converged", "")
    by = {}
    for r in summaries:
        by.setdefault(r["frame_id"], {})[r["input_yaw_halfstep_deg"]] = r
    for frame, h in by.items():
        a, b = h[0.25], h[0.5]
        da = np.array([a[k] for k in ("d_output_long_d_seed_yaw_m_per_rad", "d_output_lateral_d_seed_yaw_m_per_rad", "d_output_z_d_seed_yaw_m_per_rad")], float)
        db = np.array([b[k] for k in ("d_output_long_d_seed_yaw_m_per_rad", "d_output_lateral_d_seed_yaw_m_per_rad", "d_output_z_d_seed_yaw_m_per_rad")], float)
        for r in summaries:
            if r["frame_id"] == frame:
                r["position_derivative_step_difference_norm_m_per_rad"] = float(np.linalg.norm(db-da))
                r["position_derivative_step_ratio"] = float(np.linalg.norm(db)/(np.linalg.norm(da)+1e-15))
                r["horizontal_derivative_magnitude"] = float(np.linalg.norm([r["d_output_long_d_seed_yaw_m_per_rad"],r["d_output_lateral_d_seed_yaw_m_per_rad"]]))
                if r["input_yaw_halfstep_deg"] == 0.5:
                    r["horizontal_derivative_step_ratio"] = float(np.linalg.norm(db[:2])/(np.linalg.norm(da[:2])+1e-15))
                even_pos = np.array([r["even_long_m"], r["even_lateral_m"], r["even_z_m"]])
                deriv_pos = np.array([r["d_output_long_d_seed_yaw_m_per_rad"],
                                      r["d_output_lateral_d_seed_yaw_m_per_rad"],
                                      r["d_output_z_d_seed_yaw_m_per_rad"]])
                r["even_response_to_odd_halfresponse_ratio"] = float(np.linalg.norm(even_pos) /
                    (np.linalg.norm(deriv_pos)*math.radians(r["input_yaw_halfstep_deg"])+1e-15))
                even_xy=np.array([r["even_long_m"],r["even_lateral_m"]])
                deriv_xy=np.array([r["d_output_long_d_seed_yaw_m_per_rad"],r["d_output_lateral_d_seed_yaw_m_per_rad"]])
                r["even_xy_response_to_odd_halfresponse_ratio"] = float(np.linalg.norm(even_xy) /
                    (np.linalg.norm(deriv_xy)*math.radians(r["input_yaw_halfstep_deg"])+1e-15))
    write_csv(out/"frontend_yaw_cross_sensitivity.csv", summaries)
    write_csv(out/"frontend_yaw_perturb_responses.csv", response_rows)
    try:
        import matplotlib.pyplot as plt
        frames=["22718","23166","41388"]; x=np.arange(len(frames)); w=.19
        series=[]
        for label, source, step in (("NDT ±0.25°",None,0.25),("NDT ±0.5°",None,0.5),
                                    ("small_gicp ±0.5°",args.g1_matrix,0.5),("FAR CUDA-GICP ±0.5°",args.g2_matrix,0.5)):
            vals=[]
            for frame in frames:
                if source is None:
                    row=next(z for z in summaries if z["frame_id"]==frame and z["input_yaw_halfstep_deg"]==step)
                    vals.append(math.hypot(float(row["d_output_long_d_seed_yaw_m_per_rad"]),float(row["d_output_lateral_d_seed_yaw_m_per_rad"])))
                else:
                    row=next((z for z in rows(source) if z["physical_frame_id"]==frame and z["input_axis"]=="yaw"),None)
                    vals.append(math.hypot(float(row["d_out_long_d_in"]),float(row["d_out_lateral_d_in"])) if row and row.get("d_out_long_d_in") not in ("","nan") else float("nan"))
            series.append((label,vals))
        fig,ax=plt.subplots(figsize=(9,4.8))
        for j,(label,vals) in enumerate(series): ax.bar(x+(j-1.5)*w,vals,w,label=label)
        ax.set_xticks(x,frames); ax.set_xlabel("Physical frame ID"); ax.set_ylabel("Horizontal output response (m/rad)")
        ax.set_title("Seed map-yaw perturbation response; fixed Scan and ROI")
        ax.set_yscale("symlog",linthresh=0.03); ax.grid(axis="y",alpha=.25); ax.legend(fontsize=8)
        fig.tight_layout(); fig.savefig(out/"frontend_yaw_cross_sensitivity.png",dpi=160); plt.close(fig)
    except ImportError:
        pass


def backend_analysis(args, out):
    lidar = rows(args.prior_dir/"lidar_observation.csv")
    prod = [r for r in rows(args.production_paired) if r.get("production_x") and r.get("production_y")]
    prod.sort(key=lambda r: int(r["header_ns"]))
    stamps = np.fromiter((int(r["header_ns"]) for r in prod), dtype=np.int64)
    records = []
    for row in lidar:
        v = json.loads(row["values_json"])
        P = mat(v.get("prior_state_covariance"), 15, 15)
        H = mat(v.get("observation_jacobian"), 6, 15)
        S = mat(v.get("innovation_covariance"), 6, 6)
        K = mat(v.get("kalman_gain"), 15, 6)
        r = vec(v.get("raw_innovation"), 6)
        dp = vec(v.get("header_joseph_dp_map"), 3)
        if any(x is None for x in (P,H,S,K,r,dp)) or not all(np.isfinite(x).all() for x in (P,H,S,K,r,dp)):
            continue
        # Measurement residual contract: map position [m], prior-body right attitude [rad].
        dp_pos = K[0:3, 0:3] @ r[:3]
        dp_att = K[0:3, 3:6] @ r[3:]
        dv_pos = K[3:6, 0:3] @ r[:3]
        dv_att = K[3:6, 3:6] @ r[3:]
        total = K[:6, :] @ r
        t = int(v.get("header_ns", row["header_ns"]))
        i = int(np.searchsorted(stamps, t)); i = min(max(i, 0), len(prod)-1)
        if i and abs(int(prod[i-1]["header_ns"])-t) < abs(int(prod[i]["header_ns"])-t): i -= 1
        ref = prod[i]
        speed = float(ref["production_path_speed_mps"] or "nan")
        curvature = float(ref["production_path_curvature_1pm"] or "nan")
        before, after = interp_xy(prod, stamps, t-50_000_000), interp_xy(prod, stamps, t+50_000_000)
        tangent = None
        # Do not assign a Frenet tangent during the static stratum.
        if speed >= 0.5 and before is not None and after is not None:
            d = after-before; n = float(np.linalg.norm(d))
            if n > 1e-5: tangent = d/n
        lateral = np.array([-tangent[1], tangent[0]]) if tangent is not None else None
        def proj(x):
            return (float(x[:2]@tangent), float(x[:2]@lateral), float(x[2])) if tangent is not None else (float("nan"),)*3
        ppos = proj(dp_pos); patt = proj(dp_att); vpos = proj(dv_pos); vatt = proj(dv_att)
        def cosine(a,b):
            d=float(np.linalg.norm(a)*np.linalg.norm(b))
            return float(a@b/d) if d>1e-18 else float("nan")
        correction_error = float(np.linalg.norm(total[:3]-dp))
        accepted = v.get("acceptance_reason", row["message"]) in ("ACCEPT", "ACCEPT_ROBUST_INFLATION")
        records.append({"observation_id":v.get("observation_id",""),"event_id":v.get("event_id",""),"header_ns":t,
            "acceptance_reason":v.get("acceptance_reason",row["message"]),"accepted":int(accepted),"reference_speed_mps":speed,
            "curvature_1pm":curvature,"attitude_innovation_norm_rad":float(np.linalg.norm(r[3:])),
            "dp_pos_map_x_m":dp_pos[0],"dp_pos_map_y_m":dp_pos[1],"dp_pos_map_z_m":dp_pos[2],
            "dp_att_map_x_m":dp_att[0],"dp_att_map_y_m":dp_att[1],"dp_att_map_z_m":dp_att[2],
            "dv_pos_map_x_mps":dv_pos[0],"dv_pos_map_y_mps":dv_pos[1],"dv_pos_map_z_mps":dv_pos[2],
            "dv_att_map_x_mps":dv_att[0],"dv_att_map_y_mps":dv_att[1],"dv_att_map_z_mps":dv_att[2],
            "dp_pos_norm_m":float(np.linalg.norm(dp_pos)),"dp_att_norm_m":float(np.linalg.norm(dp_att)),
            "dv_pos_norm_mps":float(np.linalg.norm(dv_pos)),"dv_att_norm_mps":float(np.linalg.norm(dv_att)),
            "dp_pos_long_m":ppos[0],"dp_pos_lat_m":ppos[1],"dp_pos_vertical_m":ppos[2],
            "dp_att_long_m":patt[0],"dp_att_lat_m":patt[1],"dp_att_vertical_m":patt[2],
            "dv_pos_long_mps":vpos[0],"dv_pos_lat_mps":vpos[1],"dv_pos_vertical_mps":vpos[2],
            "dv_att_long_mps":vatt[0],"dv_att_lat_mps":vatt[1],"dv_att_vertical_mps":vatt[2],
            "dp_components_cosine":cosine(dp_pos,dp_att),"dv_components_cosine":cosine(dv_pos,dv_att),
            "dp_sum_over_component_norms":float(np.linalg.norm(dp_pos+dp_att)/(np.linalg.norm(dp_pos)+np.linalg.norm(dp_att)+1e-18)),
            "dv_sum_over_component_norms":float(np.linalg.norm(dv_pos+dv_att)/(np.linalg.norm(dv_pos)+np.linalg.norm(dv_att)+1e-18)),
            "K_r_position_vs_recorded_dp_error_m":correction_error,
            "K_r_velocity_x":total[3],"K_r_velocity_y":total[4],"K_r_velocity_z":total[5],
            "tangent_available":int(tangent is not None)})
    write_csv(out/"eskf_innovation_contributions.csv", records)
    attitude_p95 = percentile([r["attitude_innovation_norm_rad"] for r in records],95)
    groupers = {
      "all":lambda x:True,
      "static_lt0.5":lambda x:np.isfinite(x["reference_speed_mps"]) and x["reference_speed_mps"]<0.5,
      "moving_ge0.5":lambda x:np.isfinite(x["reference_speed_mps"]) and x["reference_speed_mps"]>=0.5,
      "speed_0.5_3":lambda x:0.5<=x["reference_speed_mps"]<3,
      "speed_3_10":lambda x:3<=x["reference_speed_mps"]<10,
      "speed_10_20":lambda x:10<=x["reference_speed_mps"]<20,
      "speed_20_25":lambda x:20<=x["reference_speed_mps"]<25,
      "speed_25_30":lambda x:25<=x["reference_speed_mps"]<30,
      "speed_ge30":lambda x:x["reference_speed_mps"]>=30,
      "moving_straight_abs_curv_lt0.01":lambda x:x["reference_speed_mps"]>=0.5 and np.isfinite(x["curvature_1pm"]) and abs(x["curvature_1pm"])<0.01,
      "moving_bend_abs_curv_ge0.01":lambda x:x["reference_speed_mps"]>=0.5 and np.isfinite(x["curvature_1pm"]) and abs(x["curvature_1pm"])>=0.01,
      "high_speed_bend_ge25":lambda x:x["reference_speed_mps"]>=25 and np.isfinite(x["curvature_1pm"]) and abs(x["curvature_1pm"])>=0.01,
      "large_attitude_innovation_ge_p95":lambda x:x["attitude_innovation_norm_rad"]>=attitude_p95,
      "high_speed_bend_large_attitude":lambda x:x["reference_speed_mps"]>=25 and np.isfinite(x["curvature_1pm"]) and abs(x["curvature_1pm"])>=0.01 and x["attitude_innovation_norm_rad"]>=attitude_p95,
    }
    summaries=[]
    for group, pred in groupers.items():
        g=[x for x in records if pred(x)]
        for name,norm_key,axes in (("dp_from_position_innovation","dp_pos_norm_m",("dp_pos_long_m","dp_pos_lat_m","dp_pos_vertical_m")),
          ("dp_from_attitude_innovation","dp_att_norm_m",("dp_att_long_m","dp_att_lat_m","dp_att_vertical_m")),
          ("dv_from_position_innovation","dv_pos_norm_mps",("dv_pos_long_mps","dv_pos_lat_mps","dv_pos_vertical_mps")),
          ("dv_from_attitude_innovation","dv_att_norm_mps",("dv_att_long_mps","dv_att_lat_mps","dv_att_vertical_mps"))):
            s={"group":group,"n":len(g),"contribution":name,"norm_p50":percentile([x[norm_key] for x in g],50),
               "norm_p95":percentile([x[norm_key] for x in g],95),"norm_p99":percentile([x[norm_key] for x in g],99)}
            map_axes = {"dp_from_position_innovation":("dp_pos_map_x_m","dp_pos_map_y_m","dp_pos_map_z_m"),
                        "dp_from_attitude_innovation":("dp_att_map_x_m","dp_att_map_y_m","dp_att_map_z_m"),
                        "dv_from_position_innovation":("dv_pos_map_x_mps","dv_pos_map_y_mps","dv_pos_map_z_mps"),
                        "dv_from_attitude_innovation":("dv_att_map_x_mps","dv_att_map_y_mps","dv_att_map_z_mps")}
            for axis in axes + map_axes[name]:
                vals=[x[axis] for x in g if np.isfinite(x[axis])]
                stem=axis.rsplit("_",1)[0]
                s[stem+"_n"]=len(vals); s[stem+"_signed_p50"]=percentile(vals,50)
                s[stem+"_signed_p95"]=percentile(vals,95); s[stem+"_signed_p99"]=percentile(vals,99)
                s[stem+"_abs_p50"]=percentile(np.abs(vals),50); s[stem+"_abs_p95"]=percentile(np.abs(vals),95)
                s[stem+"_abs_p99"]=percentile(np.abs(vals),99)
            summaries.append(s)
        summaries.append({"group":group,"n":len(g),"contribution":"component_relation",
          "dp_cosine_p50":percentile([x["dp_components_cosine"] for x in g],50),
          "dp_sum_ratio_p50":percentile([x["dp_sum_over_component_norms"] for x in g],50),
          "dp_sum_ratio_p05":percentile([x["dp_sum_over_component_norms"] for x in g],5),
          "dv_cosine_p50":percentile([x["dv_components_cosine"] for x in g],50),
          "dv_sum_ratio_p50":percentile([x["dv_sum_over_component_norms"] for x in g],50),
          "dv_sum_ratio_p05":percentile([x["dv_sum_over_component_norms"] for x in g],5),
          "max_Kr_position_reconstruction_error_m":max((x["K_r_position_vs_recorded_dp_error_m"] for x in g),default=float("nan"))})
    write_csv(out/"eskf_contribution_summary.csv", summaries)
    # Figure: component correction magnitude in moving/stationary/high-speed bend strata.
    try:
        import matplotlib.pyplot as plt
        selected=["static_lt0.5","moving_ge0.5","speed_25_30","speed_ge30","high_speed_bend_ge25"]
        labels=["Static","Moving","25–30 m/s",">=30 m/s","Fast bends"]
        fig,ax=plt.subplots(figsize=(9,4.8))
        x=np.arange(len(selected)); width=.19
        colors=["#315a7d","#cf6b46","#5f9e6e","#a985c7"]
        names=[("dp_from_position_innovation","Δp ← position"),("dp_from_attitude_innovation","Δp ← attitude"),
               ("dv_from_position_innovation","Δv ← position"),("dv_from_attitude_innovation","Δv ← attitude")]
        for j,(name,label) in enumerate(names):
            vals=[]
            for gname in selected:
                q=next((z for z in summaries if z["group"]==gname and z["contribution"]==name),{})
                vals.append(float(q.get("norm_p95",0) or 0))
            ax.bar(x+(j-1.5)*width,vals,width,label=label,color=colors[j])
        ax.set_xticks(x,labels); ax.set_ylabel("P95 contribution magnitude (m or m/s)")
        ax.set_title("I10-P5-S1 fixed-event ESKF update contribution")
        ax.grid(axis="y",alpha=.25); ax.legend(ncols=2,fontsize=8); fig.tight_layout()
        fig.savefig(out/"eskf_contribution_p95.png",dpi=160); plt.close(fig)
    except ImportError:
        pass
    return records, attitude_p95


def joint_counterfactual(args, out, records, attitude_p95):
    frame="22718"
    sens={r["physical_frame_id"]:r for r in rows(args.seed_inputs)}[frame]
    obs=None
    for row in rows(args.prior_dir/"lidar_observation.csv"):
        v=json.loads(row["values_json"])
        if v.get("observation_id")==frame and v.get("header_ns")==sens["header_ns"]:
            obs=(v,row); break
    if obs is None: raise RuntimeError("No exact frame 22718 observation_id/Header with P/H/S/K")
    v,row=obs; K=mat(v["kalman_gain"],15,6); r0=vec(v["raw_innovation"],6)
    profile=[]
    for candidate in (args.p2_dir/f"sensitivity_{frame}"/"profile").glob("lidar_ndt_runtime_profiling_*.csv"):
        data=rows(candidate)
        if data: profile.append(data)
    if len(profile)!=1: raise RuntimeError(f"expected one nonempty profile for {frame}")
    prof={int(x["sensor_stamp_ns"]):x for x in profile[0]}
    manifest=json.loads((args.p2_dir/f"sensitivity_{frame}"/"manifest.json").read_text())
    cases={c.get("perturb_case"):c for c in manifest["cases"] if c.get("physical_frame_id")==frame}
    zero=prof[int(cases["zero"]["stamp_ns"])]
    Rzero=rpy_matrix(*(float(zero[k]) for k in ("ndt_roll","ndt_pitch","ndt_yaw")))
    outrows=[]
    for hdeg in (0.25,0.5):
      for sign in ("plus","minus"):
        case=cases[f"yaw_{sign}_{hdeg:g}"]; z=prof[int(case["stamp_ns"])]
        Rnew=rpy_matrix(*(float(z[k]) for k in ("ndt_roll","ndt_pitch","ndt_yaw")))
        dpos=np.array([float(z[k])-float(zero[k]) for k in ("ndt_x","ndt_y","ndt_z")])
        # r_att = Log(R_prior^T R_z). For a changed observation, use
        # R_prior^T R_new = Exp(r0_att) * (R_z0^T R_new), retaining the
        # recorded original innovation without substituting a nearby prior.
        datt=so3_log(so3_exp(r0[3:]) @ (Rzero.T@Rnew))-r0[3:]
        dr=np.r_[dpos,datt]
        dcor=K@dr
        dpos_from_pos=K[0:3,0:3]@dpos
        dpos_from_att=K[0:3,3:6]@datt
        dvel_from_pos=K[3:6,0:3]@dpos
        dvel_from_att=K[3:6,3:6]@datt
        outrows.append({"physical_frame_id":frame,"observation_id":v["observation_id"],"event_id":v["event_id"],
          "header_ns":v["header_ns"],"input_seed_yaw_perturb_deg":case["perturb_case"],"match_converged":z["converged"],
          "match_exit_reason":z["exit_reason"],"match_iterations":z["iterations"],
          "delta_match_position_map_x_m":dpos[0],"delta_match_position_map_y_m":dpos[1],"delta_match_position_map_z_m":dpos[2],
          "delta_residual_attitude_prior_right_x_rad":datt[0],"delta_residual_attitude_prior_right_y_rad":datt[1],
          "delta_residual_attitude_prior_right_z_rad":datt[2],
          "fixed_K_delta_dp_from_position_residual_x_m":dpos_from_pos[0],"fixed_K_delta_dp_from_position_residual_y_m":dpos_from_pos[1],"fixed_K_delta_dp_from_position_residual_z_m":dpos_from_pos[2],
          "fixed_K_delta_dp_from_attitude_residual_x_m":dpos_from_att[0],"fixed_K_delta_dp_from_attitude_residual_y_m":dpos_from_att[1],"fixed_K_delta_dp_from_attitude_residual_z_m":dpos_from_att[2],
          "fixed_K_delta_dv_from_position_residual_x_mps":dvel_from_pos[0],"fixed_K_delta_dv_from_position_residual_y_mps":dvel_from_pos[1],"fixed_K_delta_dv_from_position_residual_z_mps":dvel_from_pos[2],
          "fixed_K_delta_dv_from_attitude_residual_x_mps":dvel_from_att[0],"fixed_K_delta_dv_from_attitude_residual_y_mps":dvel_from_att[1],"fixed_K_delta_dv_from_attitude_residual_z_mps":dvel_from_att[2],
          "fixed_K_total_delta_dp_norm_m":float(np.linalg.norm(dcor[:3])),"fixed_K_total_delta_dv_norm_mps":float(np.linalg.norm(dcor[3:]))})
    write_csv(out/"joint_22718_fixed_gain_counterfactual.csv",outrows)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--prior-dir",required=True,type=Path)
    p.add_argument("--production-paired",required=True,type=Path)
    p.add_argument("--seed-inputs",required=True,type=Path)
    p.add_argument("--p2-dir",required=True,type=Path)
    p.add_argument("--g1-matrix",required=True,type=Path)
    p.add_argument("--g2-matrix",required=True,type=Path)
    p.add_argument("--out-dir",required=True,type=Path)
    a=p.parse_args(); a.out_dir.mkdir(parents=True,exist_ok=True)
    frontend_analysis(a,a.out_dir)
    records,p95=backend_analysis(a,a.out_dir)
    joint_counterfactual(a,a.out_dir,records,p95)
    valid=[r for r in records if r["K_r_position_vs_recorded_dp_error_m"]<1e-8]
    if len(valid) != len(records):
        raise RuntimeError(f"position K*r reconstruction failed for {len(records)-len(valid)} rows")
    print(f"complete P/H/S/K events={len(records)} accepted={sum(r['accepted'] for r in records)} K*r position reconstruction <1e-8 m: {len(valid)}/{len(records)}; attitude innovation norm P95={p95:.9g} rad")
    print(f"output={a.out_dir}")

if __name__=="__main__": main()
