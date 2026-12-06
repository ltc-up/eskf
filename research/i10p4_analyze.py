#!/usr/bin/env python3
"""Analyze fixed G1 attitude ablations against the repaired A0 state probe."""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
import numpy as np

ORIGIN = 1791995938856317251


def read_state(path):
    rows = []
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            stamp_key='header_ns' if 'header_ns' in row else 'stamp_ns'
            t = (int(row[stamp_key]) - ORIGIN) * 1e-9
            def val(k):
                key={'px':'x','py':'y','pz':'z'}.get(k,k)
                return float(row[key if key in row else k])
            qx, qy, qz, qw = (val(k) for k in ('qx', 'qy', 'qz', 'qw'))
            roll = math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy))
            pitch = math.asin(max(-1., min(1., 2*(qw*qy-qz*qx))))
            yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
            rows.append((t, *(val(k) for k in ('px','py','pz','vx','vy','vz')),
                         roll, pitch, yaw))
    return np.asarray(rows, dtype=float)


def pct(x):
    x = np.asarray(x, dtype=float)
    return {f'p{p}': float(np.percentile(x,p)) for p in (50,95,99)} | {'max':float(np.max(x))}


def state_comparison(candidate, baseline):
    b = baseline[(baseline[:,0] >= 270) & (baseline[:,0] <= 490)]
    c = candidate[(candidate[:,0] >= 270) & (candidate[:,0] <= 490)]
    # Prefer extracted 100-Hz Odometry; allow one nominal 100-Hz sample of timing jitter.
    bi = np.searchsorted(b[:,0], c[:,0]).clip(0, len(b)-1)
    prev = np.clip(bi-1,0,len(b)-1)
    bi = np.where(np.abs(b[prev,0]-c[:,0]) < np.abs(b[bi,0]-c[:,0]), prev, bi)
    keep=np.abs(b[bi,0]-c[:,0]) <= .02
    c,b,c_t=c[keep],b[bi[keep]],c[keep,0]
    dp=np.linalg.norm(c[:,1:4]-b[:,1:4],axis=1)
    drpy=np.degrees(np.arctan2(np.sin(c[:,7:10]-b[:,7:10]),np.cos(c[:,7:10]-b[:,7:10])))
    eval_count=int(np.sum((candidate[:,0]>=270)&(candidate[:,0]<=490)))
    result={'paired':int(len(c)),'pair_coverage':float(len(c)/max(1,eval_count)),
            'xy_separation_m':pct(np.linalg.norm(c[:,1:3]-b[:,1:3],axis=1)),
            'xyz_separation_m':pct(dp),'abs_roll_diff_deg':pct(np.abs(drpy[:,0])),
            'abs_pitch_diff_deg':pct(np.abs(drpy[:,1])),'abs_yaw_diff_deg':pct(np.abs(drpy[:,2]))}
    result['first_xy_gt_0p1_s']=float(c_t[np.argmax(np.linalg.norm(c[:,1:3]-b[:,1:3],axis=1)>.1)]) if np.any(np.linalg.norm(c[:,1:3]-b[:,1:3],axis=1)>.1) else None
    result['window_separation']={}
    for lo,hi in ((280,300),(300,410),(410,415),(415,420),(420,450),(450,460),(460,470),(470,490)):
        m=(c[:,0]>=lo)&(c[:,0]<hi)
        if np.any(m):
            result['window_separation'][f'{lo}-{hi}']={
                'rows':int(m.sum()),'xy_m':pct(np.linalg.norm(c[m,1:3]-b[m,1:3],axis=1)),
                'roll_diff_deg':pct(np.abs(drpy[m,0])),'pitch_diff_deg':pct(np.abs(drpy[m,1])),
                'yaw_diff_deg':pct(np.abs(drpy[m,2]))}
    for lo,hi in ((280,300),(300,410),(410,415),(415,420),(420,450),(450,460),(460,470),(470,490)):
        a=c[(c[:,0]>=lo)&(c[:,0]<hi)]
        if len(a)<2: continue
        result.setdefault('candidate_window_displacement',{})[f'{lo}-{hi}']={
            'rows':len(a),'dpos_m':(a[-1,1:4]-a[0,1:4]).tolist(),
            'droll_deg':math.degrees(a[-1,7]-a[0,7]),'dpitch_deg':math.degrees(a[-1,8]-a[0,8]),
            'max_xy_speed_mps':float(np.max(np.linalg.norm(a[:,4:6],axis=1)))}
    return result


def gate_summary(path):
    reason=Counter(); common=Counter(); n=0; dims=Counter(); active_nis=[]; projected_only=0
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            if row.get('name')!='eskf_localizer/lidar_observation': continue
            v=json.loads(row['values_json']); t=(int(v['header_ns'])-ORIGIN)*1e-9
            if not 280<=t<450: continue
            n+=1; r=v.get('acceptance_reason',v.get('message','UNKNOWN')); reason[r]+=1
            dims[v.get('dimension','0')]+=1
            try:
                pn=float(v.get('reference_gate_statistic','nan'))
                fn=float(v.get('counterfactual_full6d_reference_nis','nan'))
                fp=v.get('counterfactual_full6d_physical_gate')=='pass'
                an=float(v.get('nis','nan'))
                if math.isfinite(an): active_nis.append(an)
                subpass=math.isfinite(pn) and pn <= (18.466827 if int(v.get('dimension','0'))==4 else 22.457744)
                fullpass=math.isfinite(fn) and fn<=22.457744 and fp
                if subpass and fullpass: common['both_gate_spaces_pass']+=1
                elif subpass and not fullpass: common['projected_only_pass']+=1
                elif fullpass and not subpass: common['full6d_only_pass']+=1
                else: common['both_reject']+=1
                if r.startswith('ACCEPT') and subpass and not fullpass: projected_only+=1
            except (ValueError,TypeError): common['counterfactual_missing']+=1
    return {'frames':n,'reason_counts':dict(reason),'dimension_counts':dict(dims),
            'same_prior_gate_intersection':dict(common),'accepted_projected_only':projected_only,
            'active_model_nis':pct(active_nis) if active_nis else None}


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('candidate',type=Path); ap.add_argument('baseline',type=Path)
    ap.add_argument('diagnostics',type=Path); ap.add_argument('output',type=Path); a=ap.parse_args()
    c=read_state(a.candidate); b=read_state(a.baseline)
    out={'candidate':str(a.candidate),'baseline':str(a.baseline),
         'state':state_comparison(c,b),'gates':gate_summary(a.diagnostics),
         'interpretation_limit':'Fixed recorded frontend measurements; no matcher or Seed feedback. Not absolute accuracy or closed-loop recovery.'}
    a.output.parent.mkdir(parents=True,exist_ok=True); a.output.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))


if __name__=='__main__': main()
