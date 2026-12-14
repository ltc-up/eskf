#!/usr/bin/env python3
"""Compute same-Header relative pose errors for the saved trajectory arms."""
import csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ARCH=Path('/media/ltc/新加卷/autoeagle/phase_ct1_continuous_trajectory_2026-12-14')
GT=Path('/media/ltc/新加卷/autoeagle/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
METHODS=('CT0','CT-D','CT1','CT3')
HORIZONS_MS=(10,20,50,100,200,500,1000)

def qstat(a):
    a=np.asarray(a,float)
    return {'count':len(a),'rmse':float(np.sqrt(np.mean(a*a))),'p50':float(np.percentile(a,50)),
            'p95':float(np.percentile(a,95)),'p99':float(np.percentile(a,99)),'max':float(np.max(a))}

def main():
    rows=list(csv.DictReader((ARCH/'sim1_per_query.csv').open()))
    times=np.array([int(r['state_header_ns']) for r in rows],dtype=np.int64)
    gt=list(csv.DictReader(GT.open())); gt_t=np.array([int(r['header_ns']) for r in gt],dtype=np.int64)
    gt_p=np.array([[float(r[k]) for k in ('x','y','z')] for r in gt])
    gt_q=Rotation.from_quat(np.array([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in gt]))
    gt_slerp=Slerp((gt_t-gt_t[0])*1e-9,gt_q)
    def gt_at_many(t):
        t=np.asarray(t,dtype=np.int64)
        p=np.column_stack([np.interp(t,gt_t,gt_p[:,k]) for k in range(3)])
        q=gt_slerp((t-gt_t[0])*1e-9)
        return p,q
    out={}
    for m in METHODS:
        out[m]={}
        for horizon in HORIZONS_MS:
            i0=[]; i1=[]
            for i,r in enumerate(rows):
                if not r.get(m+'_px'): continue
                target=int(times[i])+horizon*1_000_000
                j=int(np.searchsorted(times,target))
                if j>=len(rows) or abs(times[j]-target)>3_000_000 or not rows[j].get(m+'_px'):
                    continue
                i0.append(i); i1.append(j)
            if not i0:
                continue
            a=Rotation.from_quat(np.array([[float(rows[i][m+'_q'+k]) for k in 'xyzw'] for i in i0]))
            b=Rotation.from_quat(np.array([[float(rows[j][m+'_q'+k]) for k in 'xyzw'] for j in i1]))
            pa=np.array([[float(rows[i][m+'_p'+k]) for k in 'xyz'] for i in i0]); pb=np.array([[float(rows[j][m+'_p'+k]) for k in 'xyz'] for j in i1])
            t0=np.array([int(rows[i][m+'_score_header_ns']) for i in i0]); t1=np.array([int(rows[j][m+'_score_header_ns']) for j in i1])
            gp0,gq0=gt_at_many(t0); gp1,gq1=gt_at_many(t1)
            est_dp=a.inv().apply(pb-pa); gt_dp=gq0.inv().apply(gp1-gp0)
            trans=np.linalg.norm(est_dp-gt_dp,axis=1)
            est_dr=a.inv()*b; gt_dr=gq0.inv()*gq1
            rot=(gt_dr.inv()*est_dr).magnitude()
            out[m][str(horizon)]={'relative_translation_m':qstat(trans),'relative_rotation_rad':qstat(rot),
                                  'scored':len(trans)}
    (ARCH/'relative_kinematics.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))

if __name__=='__main__': main()
