#!/usr/bin/env python3
"""Reattribute the archived ten-second stationary LiDAR-on/off run by scan event."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def rows(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w=csv.DictWriter(f, fieldnames=list(data[0]))
        w.writeheader(); w.writerows(data)


def trace_pose(data, t, lever):
    stamps=data["t"]
    if t < stamps[0] or t > stamps[-1]: raise RuntimeError("time outside legacy trace")
    hi=min(int(np.searchsorted(stamps,t)),len(stamps)-1);lo=max(hi-1,0)
    a=0 if hi==lo else (t-stamps[lo])/(stamps[hi]-stamps[lo])
    rot=(Rotation.from_quat(data["q"][lo]) if hi==lo else
         Slerp(stamps[[lo,hi]].astype(float),Rotation.from_quat(data["q"][[lo,hi]]))(
             np.asarray([float(t)]))[0])
    p=data["p"][lo]*(1-a)+data["p"][hi]*a
    return p-rot.apply(lever),rot,min(abs(t-stamps[lo]),abs(t-stamps[hi]))


def error(p,rot,gt_p,gt_rot):
    d=p-gt_p; f=gt_rot.apply([1.,0,0]);f[2]=0;f/=np.linalg.norm(f)
    l=np.array([-f[1],f[0],0.]); y=(rot.as_euler("xyz")[2]-gt_rot.as_euler("xyz")[2]+math.pi)%(2*math.pi)-math.pi
    return {"signed_lateral_m":float(d@l),"signed_longitudinal_m":float(d@f),
            "xy_m":float(np.linalg.norm(d[:2])),"z_m":float(d[2]),"yaw_deg":math.degrees(y)}


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--archive",type=Path,required=True)
    ap.add_argument("--gt",type=Path,required=True)
    ap.add_argument("--output",type=Path,required=True)
    a=ap.parse_args()
    gt=rows(a.gt);gt_t=np.asarray([int(r["header_ns"]) for r in gt],dtype=np.int64)
    gt_p=np.asarray([[float(r[k]) for k in ("x","y","z")] for r in gt])
    gt_q=np.asarray([[float(r[k]) for k in ("qx","qy","qz","qw")] for r in gt])
    gt_slerp=Slerp(gt_t.astype(float),Rotation.from_quat(gt_q))
    def gt_at(t):
        hi=min(int(np.searchsorted(gt_t,t)),len(gt_t)-1);lo=max(hi-1,0)
        f=0 if hi==lo else (t-gt_t[lo])/(gt_t[hi]-gt_t[lo])
        return gt_p[lo]*(1-f)+gt_p[hi]*f,gt_slerp(np.asarray([float(t)]))[0]
    root=a.archive
    on_dir=root/"fa8_mc_10s/run_01"
    off_dir=root/"fa8_mc_10s_no_lidar/run_01"
    if not on_dir.exists(): on_dir=root/"fa8_mc_10s_2026-12-16/run_01"
    if not off_dir.exists(): off_dir=root/"fa8_mc_10s_no_lidar_2026-12-16/run_01"
    mc_on,mc_off=on_dir,off_dir
    prm=rows if False else None
    import yaml
    params=yaml.safe_load((mc_on/"parameters.yaml").read_text())["/**"]["ros__parameters"]
    lever=np.asarray(params["extrinsics"]["imu_bosch"][:3],float)
    def load_state(path):
        r=rows(path);t=np.asarray([int(x["stamp_ns"]) for x in r],dtype=np.int64)
        return {"t":t,"p":np.asarray([[float(x[k]) for k in ("px","py","pz")] for x in r]),
                "q":np.asarray([[float(x[k]) for k in ("qx","qy","qz","qw")] for x in r])}
    on=load_state(mc_on/"state_trace.csv");off=load_state(mc_off/"state_trace.csv")
    event_rows=rows(mc_on/"event_trace.csv")
    lidar=[r for r in event_rows if r["source"]=="LIDAR"]
    fused=[r for r in lidar if r["measurement_fused"]=="1"]
    if not fused: raise RuntimeError("no fused LiDAR events in archive")
    first=fused[0]
    rows_out=[]
    for r in [first, fused[-1]]:
        for stage,xyzkey,tkey in (("frontier_before",("before_x","before_y","before_z"),"frontier_before_ns"),
                                  ("frontier_after",("after_x","after_y","after_z"),"frontier_after_ns")):
            t=int(r[tkey]);gtpos,gtrot=gt_at(t)
            qtime=min(on["t"],key=lambda x:abs(int(x)-t))
            _, qrot, dt=trace_pose(on,int(qtime),lever)
            imu=np.asarray([float(r[k]) for k in xyzkey]);base=imu-qrot.apply(lever)
            e=error(base,qrot,gtpos,gtrot)
            rows_out.append({"observation_id":r["observation_id"],"event_header_ns":r["event_stamp_ns"],
                "event_frontier_ns":t,"stage":stage,"accepted":r["accepted"],"fused":r["measurement_fused"],
                "frontier_xyz_imu_m":json.dumps(imu.tolist()),"signed_lateral_error_m":e["signed_lateral_m"],
                "signed_longitudinal_error_m":e["signed_longitudinal_m"],"xy_error_m":e["xy_m"],
                "z_error_m":e["z_m"],"yaw_error_deg_estimated_from_trace":e["yaw_deg"],
                "legacy_state_trace_nearest_rosnow_delta_ns":int(dt),
                "innovation6":json.dumps([float(r[f"innovation{i}"]) for i in range(6)]),
                "Rdiag6":json.dumps([float(r[f"R{i}"]) for i in range(6)]),
                "match_pose_base_xyz_yaw":json.dumps([float(r[f"m{i}"]) for i in range(4)]),
                "nis":r["nis"],"frontier_delta_xyz_m":json.dumps([float(r[k]) for k in ("dx","dy","dz")])})
    write(a.output/"static_first_last_lidar_frontier.csv",rows_out)
    # The old state trace stamped ROS now, so this same-header evaluation is explicitly approximate.
    timeline=[]
    for t in on["t"]:
        if int(t)<off["t"][0] or int(t)>off["t"][-1]: continue
        gtpos,gtrot=gt_at(int(t));p1,r1,d1=trace_pose(on,int(t),lever);p0,r0,d0=trace_pose(off,int(t),lever)
        e1=error(p1,r1,gtpos,gtrot);e0=error(p0,r0,gtpos,gtrot)
        timeline.append({"ros_now_ns_legacy_label":int(t),"approx_gt_header_ns":int(t),
            "mc_lidar_on_lateral_m":e1["signed_lateral_m"],"mc_lidar_on_longitudinal_m":e1["signed_longitudinal_m"],
            "mc_lidar_on_xy_m":e1["xy_m"],"mc_lidar_on_yaw_deg":e1["yaw_deg"],
            "mc_no_lidar_lateral_m":e0["signed_lateral_m"],"mc_no_lidar_longitudinal_m":e0["signed_longitudinal_m"],
            "mc_no_lidar_xy_m":e0["xy_m"],"mc_no_lidar_yaw_deg":e0["yaw_deg"],
            "xy_on_minus_off_m":e1["xy_m"]-e0["xy_m"],"trace_header_uncertainty_ns":max(int(d1),int(d0))})
    write(a.output/"static_lidar_on_off_same_trace_time.csv",timeline)
    # Local NDT Match vs GT at first event's actual scan Header.
    t=int(first["event_stamp_ns"]);gp,gr=gt_at(t)
    match=np.asarray([float(first[f"m{i}"]) for i in range(3)])
    yaw=(float(first["m3"])-gr.as_euler("xyz")[2]+math.pi)%(2*math.pi)-math.pi
    first_t=int(on["t"][0]);g0,r0=gt_at(first_t);p0,q0,_=trace_pose(on,first_t,lever);po,qo,_=trace_pose(off,first_t,lever)
    gl,rl=gt_at(int(on["t"][-1]));pl,ql,_=trace_pose(on,int(on["t"][-1]),lever);pnl,qnl,_=trace_pose(off,int(off["t"][-1]),lever)
    summary={"static_window_gt_path_m":0.0131,"fused_lidar_count":len(fused),"all_lidar_count":len(lidar),
        "first_fused_lidar":{k:first[k] for k in ("event_stamp_ns","frontier_before_ns","frontier_after_ns","dx","dy","dz","dyaw","innovation0","innovation1","innovation2","innovation3","innovation4","innovation5","R0","R1","R2","R3","R4","R5","nis","m0","m1","m2","m3")},
        "first_lidar_frontier_delta_xy_m":math.hypot(float(first["dx"]),float(first["dy"])),
        "first_lidar_frontier_delta_xyz_m":math.sqrt(sum(float(first[k])**2 for k in ("dx","dy","dz"))),
        "first_ndt_match_same_scan_header_error":error(match,gr,gp,gr)|{"yaw_deg":math.degrees(yaw)},
        "first_available_state_error_lidar_on_approx_time":error(p0,q0,g0,r0),
        "first_available_state_error_no_lidar_approx_time":error(po,q0,g0,r0),
        "final_lidar_on_legacy_trace_error":error(pl,ql,gl,rl),
        "final_no_lidar_legacy_trace_error":error(pnl,qnl,gl,rl),
        "limitation":"Archived state_trace.csv stamp_ns is legacy ROS now, not Estimate Header. Event frontiers and scan Headers are exact; state-to-GT curves use the legacy label and are approximate. No exact-time full scan-time posterior x/P was saved in the static archive."}
    (a.output/"static_lidar_attribution.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary,indent=2))


if __name__=="__main__": main()
