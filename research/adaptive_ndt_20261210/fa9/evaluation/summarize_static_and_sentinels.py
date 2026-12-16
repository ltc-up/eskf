#!/usr/bin/env python3
"""Summarize FA9 static and sentinel NDT map counterfactuals from raw probes."""
import argparse, csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

def read_csv(p):
    with Path(p).open(newline="") as f: return list(csv.DictReader(f))

class GT:
    def __init__(self, rows):
        self.t=np.asarray([int(r['header_ns']) for r in rows],dtype=np.int64)
        self.p=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rows])
        self.q=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
        self.s=Slerp(self.t.astype(float),self.q)
    def at(self,t):
        j=int(np.clip(np.searchsorted(self.t,t),1,len(self.t)-1)); u=(t-self.t[j-1])/(self.t[j]-self.t[j-1])
        return self.p[j-1]*(1-u)+self.p[j]*u,self.s([float(t)])[0]

def errors(p,q,gp,gq):
    d=np.asarray(p)-gp; f=gq.apply([1.,0.,0.]); f[2]=0.; f/=np.linalg.norm(f); l=np.array([-f[1],f[0],0.])
    yaw=(gq.inv()*Rotation.from_quat(q)).as_euler('xyz')[2]
    return {'lateral_m':float(d@l),'longitudinal_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),
            'z_m':float(d[2]),'yaw_deg':float(np.degrees(yaw))}

def summarize(values):
    a=np.asarray(values,float)
    return {'n':int(a.size),'p50':float(np.median(a)) if a.size else None,
            'p95':float(np.percentile(a,95)) if a.size else None,
            'rmse':float(np.sqrt(np.mean(a*a))) if a.size else None}

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--probe',type=Path,required=True); ap.add_argument('--manifest',type=Path,required=True)
    ap.add_argument('--gt',type=Path,required=True); ap.add_argument('--outdir',type=Path,required=True); ap.add_argument('--prefix',required=True)
    a=ap.parse_args(); a.outdir.mkdir(parents=True,exist_ok=True); gt=GT(read_csv(a.gt)); man={r['label']:r for r in read_csv(a.manifest)}
    probes=json.loads(a.probe.read_text()); rows=[]
    for z in probes:
        r=man.get(z['label'])
        if not r or z.get('status')!='VALID_PROBE': continue
        gp,gq=gt.at(int(r['header_ns'])); pose=z['final_pose']; e=errors(pose['xyz'],pose['qxyzw'],gp,gq)
        rows.append({'label':z['label'],'arm':z['arm'],'header_ns':int(r['header_ns']),'converged':bool(z.get('converged')),
          'iterations':int(z.get('iterations') or 0),'coverage_fraction':float(z.get('coverage_fraction') or 0),
          'target_points':int(z.get('target_n') or 0),'source_points':int(z.get('source_n_input') or 0),'score':float(z.get('score') or 0),**e})
    path=a.outdir/f'{a.prefix}_per_frame.csv'
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]) if rows else ['label','arm']); w.writeheader(); w.writerows(rows)
    paired=[]
    by={(r['label'],r['arm']):r for r in rows}
    for label in sorted({r['label'] for r in rows}):
        x,y=by.get((label,'MapA')),by.get((label,'MapB'))
        if x and y:
            paired.append({'label':label,'mapA_xy_m':x['xy_m'],'mapB_xy_m':y['xy_m'],'xy_gain_m':x['xy_m']-y['xy_m'],
              'mapA_lateral_abs_m':abs(x['lateral_m']),'mapB_lateral_abs_m':abs(y['lateral_m']),
              'lateral_abs_gain_m':abs(x['lateral_m'])-abs(y['lateral_m']),'mapA_yaw_abs_deg':abs(x['yaw_deg']),
              'mapB_yaw_abs_deg':abs(y['yaw_deg']),'yaw_abs_gain_deg':abs(x['yaw_deg'])-abs(y['yaw_deg']),
              'mapA_iterations':x['iterations'],'mapB_iterations':y['iterations']})
    with (a.outdir/f'{a.prefix}_paired.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(paired[0]) if paired else ['label']); w.writeheader(); w.writerows(paired)
    arms={}
    for arm in ('MapA','MapB'):
        z=[r for r in rows if r['arm']==arm]
        arms[arm]={'frames':len(z),'supported_converged':sum(r['converged'] and r['iterations']>0 and r['coverage_fraction']>0 for r in z),
          'xy_abs_m':summarize([r['xy_m'] for r in z]),'lateral_signed_m':summarize([r['lateral_m'] for r in z]),
          'lateral_abs_m':summarize([abs(r['lateral_m']) for r in z]),'longitudinal_signed_m':summarize([r['longitudinal_m'] for r in z]),
          'yaw_abs_deg':summarize([abs(r['yaw_deg']) for r in z])}
    summary={'prefix':a.prefix,'rows':len(rows),'paired_frames':len(paired),'arms':arms,
      'paired_median_xy_gain_m':float(np.median([r['xy_gain_m'] for r in paired])) if paired else None,
      'paired_median_lateral_gain_m':float(np.median([r['lateral_abs_gain_m'] for r in paired])) if paired else None,
      'paired_median_yaw_abs_gain_deg':float(np.median([r['yaw_abs_gain_deg'] for r in paired])) if paired else None,
      'xy_improved_frames':sum(r['xy_gain_m']>0 for r in paired),'lateral_improved_frames':sum(r['lateral_abs_gain_m']>0 for r in paired),
      'xy_worsened_ge_5cm':sum(r['xy_gain_m']<=-.05 for r in paired)}
    (a.outdir/f'{a.prefix}_summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))
if __name__=='__main__': main()
