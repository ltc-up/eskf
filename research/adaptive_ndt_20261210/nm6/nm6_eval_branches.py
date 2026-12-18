#!/usr/bin/env python3
"""Evaluate native NM6 ESKF branches against same-time GT and archived full run."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
sys.path.insert(0,'/home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210')
import e1_geometry
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11/eskf_branches');BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2')
LEVER=np.array([1.465,-.172,.353]);H=(.1,.5,1.,2.,5.,10.)
def read(p):return list(csv.DictReader(open(p)))
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
t,p,q,speed,curv=e1_geometry.gt();grot=Slerp(t,Rotation.from_quat(q))
state=read(BASE/'states.csv');ts=np.array([int(r['stamp_ns'])*1e-9 for r in state]);ps=np.array([[float(r[k]) for k in ('px','py','pz')] for r in state]);qs=Rotation.from_quat([[float(r['q'+k]) for k in 'xyzw'] for r in state]);sr=Slerp(ts,qs)
def gt(x):return np.array([np.interp(x,t,p[:,j]) for j in range(3)]),grot([x])[0]
def archived(x):
 i=np.searchsorted(ts,x).clip(1,len(ts)-1);pos=np.array([np.interp(x,ts,ps[:,j]) for j in range(3)]);r=sr([x])[0];return pos-r.apply(LEVER),r,float((ts[i]-ts[i-1])*1000)
rows=[]
for w in ('85.8','118.6','197.7'):
 d=OUT/w;init=read(d/'initial.csv')[0];t0=int(init['stamp_ns'])*1e-9;p0=np.array([float(init[k]) for k in ('px','py','pz')]);q0=Rotation.from_quat([float(init['q'+k]) for k in 'xyzw']);p0-=q0.apply(LEVER);g0,qg0=gt(t0)
 for r in read(d/'results.csv'):
  h=float(r['horizon_s']);x=int(r['stamp_ns'])*1e-9;pos=np.array([float(r[k]) for k in ('px','py','pz')]);rot=Rotation.from_quat([float(r['q'+k]) for k in 'xyzw']);pg,qg=gt(x);pa,qa,gap=archived(x);head=qg.apply([1,0,0])[:2];head/=np.linalg.norm(head);lat=np.array([-head[1],head[0]]);diff=(pos-pg)[:2];rel=q0.inv().apply(pos-p0)[:2]-qg0.inv().apply(pg-g0)[:2];dyaw=wrap((qg.inv()*rot).as_euler('xyz')[2]);ra=(pa-pos)[:2]
  rows.append({'window':w,'branch':int(r['branch']),'horizon_s':h,'header_ns':int(r['stamp_ns']),'lateral_m':float(diff@lat),'longitudinal_m':float(diff@head),'xy_m':float(np.linalg.norm(diff)),'yaw_deg':float(np.degrees(dyaw)),'relative_long_m':float(rel[0]),'relative_lat_m':float(rel[1]),'relative_xy_m':float(np.linalg.norm(rel)),'archived_full_vs_replay_xy_m':float(np.linalg.norm(ra)) if r['branch']=='2' else None,'archived_full_gap_ms':gap if r['branch']=='2' else None,'Pxx':float(r['Pxx']),'Pyy':float(r['Pyy']),'Pyaw':float(r['Pyaw']),'rejected_events':int(r['rejected_events'])})
summary={}
for b in (0,1,2):
 summary[str(b)]={}
 for h in H:
  z=[r for r in rows if r['branch']==b and r['horizon_s']==h];summary[str(b)][str(h)]={k:{'median_abs':float(np.median(np.abs([r[k] for r in z]))),'max_abs':float(np.max(np.abs([r[k] for r in z])))} for k in ['lateral_m','longitudinal_m','xy_m','yaw_deg','relative_xy_m']}
summary['full_replay_vs_archive']={w:{str(h):next(r['archived_full_vs_replay_xy_m'] for r in rows if r['window']==w and r['branch']==2 and r['horizon_s']==h) for h in H} for w in ('85.8','118.6','197.7')}
(OUT/'branch_eval.json').write_text(json.dumps({'rows':rows,'summary':summary,'note':'Three 10s high-speed windows; branch full has fresh replay history from an archived state/P; compare against archived original before treating as an exact replay.'},indent=2));print(json.dumps(summary,indent=2))
