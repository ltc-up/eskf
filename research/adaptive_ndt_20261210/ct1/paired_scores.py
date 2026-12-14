#!/usr/bin/env python3
"""Paired common-support relative pose scoring and compact figures for CT1."""
import csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import matplotlib.pyplot as plt

ARCH=Path('/media/ltc/新加卷/autoeagle/phase_ct1_continuous_trajectory_2026-12-14')
GT=Path('/media/ltc/新加卷/autoeagle/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
MS=('CT-D','CT1','CT3'); HS=(10,20,50,100,200,500,1000)
def stats(a):
    a=np.asarray(a,float)
    return {'n':len(a),'rmse':float(np.sqrt(np.mean(a*a))),'p50':float(np.percentile(a,50)),
            'p95':float(np.percentile(a,95)),'p99':float(np.percentile(a,99)),'max':float(np.max(a))}
def main():
    rows=list(csv.DictReader((ARCH/'sim1_per_query.csv').open()))
    ts=np.array([int(r['state_header_ns']) for r in rows],np.int64)
    gt=list(csv.DictReader(GT.open())); gt_t=np.array([int(r['header_ns']) for r in gt],np.int64)
    gp=np.array([[float(r[k]) for k in ('x','y','z')] for r in gt])
    gq=Rotation.from_quat(np.array([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in gt]))
    gs=Slerp((gt_t-gt_t[0])*1e-9,gq)
    def gt_at(t):
        t=np.asarray(t,np.int64)
        return np.column_stack([np.interp(t,gt_t,gp[:,k]) for k in range(3)]),gs((t-gt_t[0])*1e-9)
    out={}
    for h in HS:
        i=np.arange(len(ts)); target=ts+h*1_000_000; j=np.searchsorted(ts,target)
        ok=(j<len(ts)); j=np.minimum(j,len(ts)-1); ok &= np.abs(ts[j]-target)<=3_000_000
        for m in MS: ok &= np.array([bool(rows[k].get(m+'_px')) for k in i]) & np.array([bool(rows[k].get(m+'_px')) for k in j])
        i=i[ok]; j=j[ok]; entry={'common_n':len(i),'methods':{}}
        if not len(i): out[str(h)]=entry; continue
        for m in MS:
            a=Rotation.from_quat(np.array([[float(rows[k][m+'_q'+q]) for q in 'xyzw'] for k in i]))
            b=Rotation.from_quat(np.array([[float(rows[k][m+'_q'+q]) for q in 'xyzw'] for k in j]))
            pa=np.array([[float(rows[k][m+'_p'+q]) for q in 'xyz'] for k in i]); pb=np.array([[float(rows[k][m+'_p'+q]) for q in 'xyz'] for k in j])
            t0=np.array([int(rows[k][m+'_score_header_ns']) for k in i]); t1=np.array([int(rows[k][m+'_score_header_ns']) for k in j])
            p0,q0=gt_at(t0); p1,q1=gt_at(t1)
            de=a.inv().apply(pb-pa); dg=q0.inv().apply(p1-p0)
            te=np.linalg.norm(de-dg,axis=1)
            re=((q0.inv()*q1).inv()*(a.inv()*b)).magnitude()*180/np.pi
            entry['methods'][m]={'relative_translation_m':stats(te),'relative_rotation_deg':stats(re)}
        out[str(h)]=entry
    (ARCH/'paired_relative_kinematics.json').write_text(json.dumps(out,indent=2)+'\n')
    # Time series plot uses each arm at the same query/header when available.
    fig,ax=plt.subplots(2,1,figsize=(13,7),sharex=True)
    t=(ts-ts[0])*1e-9
    for m,c in [('CT0','#555555'),('CT-D','#1f77b4'),('CT1','#d62728'),('CT3','#2ca02c')]:
        e=np.array([float(r[m+'_xy_m']) if r.get(m+'_xy_m') else np.nan for r in rows])
        # robustly readable 1 Hz view, 1-second centered rolling RMS at selected points
        step=100; vals=[]; tt=[]
        for k in range(step//2,len(e)-step//2,step):
            w=e[k-step//2:k+step//2]; vals.append(np.sqrt(np.nanmean(w*w))); tt.append(t[k])
        ax[0].plot(tt,vals,label=m,color=c,lw=1)
        yaw=np.array([float(r[m+'_rotation_deg']) if r.get(m+'_rotation_deg') else np.nan for r in rows])
        vals=[]; tt=[]
        for k in range(step//2,len(e)-step//2,step):
            w=yaw[k-step//2:k+step//2]; vals.append(np.sqrt(np.nanmean(w*w))); tt.append(t[k])
        ax[1].plot(tt,vals,label=m,color=c,lw=1)
    ax[0].set_ylabel('XY error, 1 s RMS (m)'); ax[1].set_ylabel('rotation error, 1 s RMS (deg)'); ax[1].set_xlabel('time from first state Header (s)')
    for a in ax: a.grid(True,alpha=.25); a.legend(ncol=4)
    fig.tight_layout(); fig.savefig(ARCH/'absolute_error_1s_rms.png',dpi=160); plt.close(fig)
    fig,ax=plt.subplots(1,2,figsize=(12,4.5))
    for m,c in [('CT-D','#1f77b4'),('CT1','#d62728'),('CT3','#2ca02c')]:
        ax[0].plot(HS,[out[str(h)]['methods'][m]['relative_translation_m']['p95'] for h in HS],'-o',label=m,color=c)
        ax[1].plot(HS,[out[str(h)]['methods'][m]['relative_rotation_deg']['p95'] for h in HS],'-o',label=m,color=c)
    ax[0].set_ylabel('relative translation error P95 (m)'); ax[1].set_ylabel('relative rotation error P95 (deg)')
    for a in ax: a.set_xlabel('horizon (ms)'); a.grid(True,alpha=.25); a.legend()
    fig.tight_layout(); fig.savefig(ARCH/'paired_relative_p95.png',dpi=160); plt.close(fig)
    print(json.dumps(out,indent=2))
if __name__=='__main__': main()
