#!/usr/bin/env python3
"""Evaluate frozen NDT source-fidelity arms against same-Header GT; no fitting."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
E=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10');R=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11')
def read(p):return list(csv.DictReader(open(p)))
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
def run(input_csv,output_json):
 gt={int(r['frame']):r for r in read(E/'analysis/gt_pairs.csv')};z=[]
 for r in read(input_csv):
  frame=int(r['frame']);g=gt[frame];p=np.array([float(r['final_'+a]) for a in 'xyz']);pg=np.array([float(g['gt_'+a]) for a in 'xyz']);q=Rotation.from_quat([float(r['final_q'+a]) for a in 'xyzw']);qg=Rotation.from_quat([float(g['gt_q'+a]) for a in 'xyzw']);head=qg.apply([1,0,0])[:2];head/=np.linalg.norm(head);lat=np.array([-head[1],head[0]]);d=(p-pg)[:2];dyaw=(qg.inv()*q).as_euler('xyz')[2]
  z.append(dict(frame=frame,window=int(g['window']),arm=r['arm'],n=int(r['source_n']),converged=r['converged']=='1',iterations=int(r['iterations']),lateral_m=float(d@lat),longitudinal_m=float(d@head),xy_m=float(np.linalg.norm(d)),yaw_deg=float(np.degrees(wrap(dyaw))),align_ms=float(r['align_ms']),total_ms=float(r['total_ms']),fitness=float(r['fitness'])))
 base={r['frame']:r for r in z if r['arm']=='archive08'};summary={}
 for arm in sorted(set(r['arm'] for r in z)):
  group=[r for r in z if r['arm']==arm];s={'frames':len(group),'converged':sum(r['converged'] for r in group)}
  for k in ('lateral_m','longitudinal_m','xy_m','yaw_deg','align_ms','total_ms'):
   v=np.array([r[k] for r in group]);s[k+'_median_abs']=float(np.median(np.abs(v)));s[k+'_p95_abs_descriptive_only']=float(np.percentile(np.abs(v),95))
  s['paired']={str(r['frame']):{'delta_abs_lateral_m':abs(base[r['frame']]['lateral_m'])-abs(r['lateral_m']),'delta_xy_m':base[r['frame']]['xy_m']-r['xy_m'],'delta_abs_yaw_deg':abs(base[r['frame']]['yaw_deg'])-abs(r['yaw_deg'])} for r in group}
  summary[arm]=s
 Path(output_json).write_text(json.dumps({'rows':z,'summary':summary,'note':'Eight sentinel frames, descriptive P95 is not an acceptance statistic'},indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':run(sys.argv[1],sys.argv[2])
