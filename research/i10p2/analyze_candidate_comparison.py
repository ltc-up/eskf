#!/usr/bin/env python3
"""Join G0/G1/G2 archived outputs by Header and summarize relative behavior."""
import csv, json, math, statistics, sys
from pathlib import Path
import bisect
import numpy as np

ARCH = Path(sys.argv[1])
AN = ARCH / 'analysis'
RUN = ARCH / 'replays'
OUT = ARCH / 'analysis' / 'candidate_comparison'
OUT.mkdir(parents=True, exist_ok=True)
GROUPS = {
 'G0': ('G0_first_lap_live', 'G0_first_lap_live_20261205'),
 'G1': ('G1_small_gicp_omp4_first_lap_live_20261205', 'G1_small_gicp_omp4_first_lap_live_20261205'),
 'G2': ('G2_first_lap_live', 'G2_far_cuda_gicp_first_lap_live_20261205')}

def read(path):
 with Path(path).open(newline='') as f: return list(csv.DictReader(f))
def qtile(a,p):
 if not a:return None
 a=sorted(a); return a[min(len(a)-1, math.ceil(p*len(a))-1)]
def vec(s):
 try: return np.asarray([float(x) for x in __import__('re').findall(r'[-+]?(?:\d*\.\d+|\d+\.?\d*)(?:[eE][-+]?\d+)?',s)],dtype=float)
 except Exception:return np.array([])

data={}
for g,(adir,rdir) in GROUPS.items():
 d=AN/adir; r=RUN/rdir
 sm=json.load(open(d/'summary.json'))
 od=read(d/'odom.csv'); mt=read(d/'lidar_match.csv'); dg=read(d/'lidar_observation.csv')
 prof=read(next((r/'ndt_profile').glob('*.csv')))
 decisions={}; gain=[]; innov=[]; correction=[]
 for row in dg:
  vs=json.loads(row['values_json']); k=int(vs.get('observation_id','-1'))
  decisions[k]=vs
  if vs.get('acceptance_reason') in ('ACCEPT','ACCEPT_ROBUST_INFLATION'):
   x=vec(vs.get('raw_innovation','')); p=vec(vs.get('header_joseph_dp_map',''))
   if len(x)>=3 and np.isfinite(x[:3]).all(): innov.append(float(np.linalg.norm(x[:3])))
   if len(p)>=3 and np.isfinite(p[:3]).all(): correction.append(float(np.linalg.norm(p[:3])))
  gainval=vs.get('gain_position_xy_norm')
  if gainval:
   try: gain.append(float(gainval))
   except: pass
 reasons={}
 for v in decisions.values():
  k=v.get('acceptance_reason','MISSING'); reasons[k]=reasons.get(k,0)+1
 times=[]
 for row in prof:
  try: x=float(row['matching_total_ms']);
  except: continue
  if math.isfinite(x): times.append(x)
 data[g]={'summary':sm,'odom':od,'match':mt,'diagnostics':decisions,'profile':prof,
   'reasons':reasons,'matching_ms':times,'innovation_xy':innov,'correction_xy':correction}

# nearest temporal interpolation of G2 onto G0; both share bag Header time.
a=data['G0']['odom']; b=sorted(data['G2']['odom'],key=lambda r:int(r['header_ns']))
tb=[int(x['header_ns']) for x in b]; paired=[]
for x in a:
 t=int(x['header_ns']); j=bisect.bisect_left(tb,t)
 if j==0 or j==len(tb): continue
 p0,p1=b[j-1],b[j]; t0,t1=int(p0['header_ns']),int(p1['header_ns'])
 if t1-t0>30_000_000: continue
 u=(t-t0)/(t1-t0); xx=(1-u)*float(p0['x'])+u*float(p1['x']); yy=(1-u)*float(p0['y'])+u*float(p1['y'])
 dx=float(x['x'])-xx; dy=float(x['y'])-yy
 paired.append({'header_ns':t,'dt_g0_g2_m':math.hypot(dx,dy),'dx_m':dx,'dy_m':dy,
   'speed_g0_mps':math.hypot(float(x.get('vx',0)),float(x.get('vy',0)))})
with (OUT/'g0_g2_header_aligned_delta.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(paired[0]));w.writeheader();w.writerows(paired)
summary={}
for g,x in data.items():
 sm=x['summary']; vals=[p['dt_g0_g2_m'] for p in paired] if g=='G2' else []
 summary[g]={
  'complete_first_lap':g in ('G0','G2'),
  'formal_odom_count':sm['formal_odom']['count'],
  'odom_frequency_median_hz':sm['formal_odom']['frequency_hz_median'],
  'path_length_m':sm['formal_odom']['path_length_m'],
  'max_speed_mps':sm['formal_odom']['speed_mps_max'],
  'matches':sm['lidar_matches']['count'],'unique_match_ids':sm['lidar_matches']['unique_ids'],
  'exact_one_header_diagnostic':sm['lidar_diagnostics']['exactly_one_header_matched_diagnostic'],
  'acceptance_reasons':x['reasons'],
  'matching_total_ms':{'p50':qtile(x['matching_ms'],.50),'p95':qtile(x['matching_ms'],.95),'p99':qtile(x['matching_ms'],.99),'max':max(x['matching_ms']) if x['matching_ms'] else None},
  'accepted_xy_innovation_m':{'p50':qtile(x['innovation_xy'],.5),'p95':qtile(x['innovation_xy'],.95),'max':max(x['innovation_xy']) if x['innovation_xy'] else None},
  'accepted_header_joseph_xy_correction_m':{'p50':qtile(x['correction_xy'],.5),'p95':qtile(x['correction_xy'],.95),'max':max(x['correction_xy']) if x['correction_xy'] else None}}
if paired:
 vals=[p['dt_g0_g2_m'] for p in paired]
 summary['G0_vs_G2_same_time']={'pairs':len(vals),'p50_m':qtile(vals,.5),'p95_m':qtile(vals,.95),'p99_m':qtile(vals,.99),'max_m':max(vals),
  'first_over_0_5m_s':next((round((p['header_ns']-int(a[0]['header_ns']))/1e9,3) for p in paired if p['dt_g0_g2_m']>.5),None)}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2,sort_keys=True)+'\n')
print(json.dumps(summary,indent=2))
