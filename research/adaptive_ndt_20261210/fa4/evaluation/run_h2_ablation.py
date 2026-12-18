#!/usr/bin/env python3
"""Run preregistered H2-B/C/D on the exact seven FA3 frozen inputs."""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import H2Objective
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import LMSettings

BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/results')

def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()

def json_safe(x):
 if isinstance(x,float) and not np.isfinite(x):return 'Infinity' if x>0 else ('-Infinity' if x<0 else 'NaN')
 if isinstance(x,dict):return {k:json_safe(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [json_safe(v) for v in x]
 if isinstance(x,np.ndarray):return json_safe(x.tolist())
 if isinstance(x,np.generic):return json_safe(x.item())
 return x

def pose(obj,fit):
 z=np.asarray(fit['z_scaled_m'],float);R=Rotation.from_rotvec(z[3:]/obj.L).as_matrix()@obj.seed_R
 return obj.seed_t+z[:3],R

def main():
 raw=json.loads((BASE/'results/candidate_alignments.json').read_text());rows=[];events=[]
 settings=LMSettings(max_iterations=60,max_rejections=12,initial_radius_m=.25,max_radius_m=2.,
  initial_damping=1e-3,accept_ratio=.1,gradient_tol=1e-5,step_tol_m=1e-6,relative_cost_tol=1e-9)
 for e in raw['events']:
  ds,frame=e['dataset'],int(e['frame']);source=ioimpl.read_pcd_xyz(e['source_path']);target=ioimpl.read_pcd_xyz(e['map_path'])
  native=json.loads((ARCH/f'native/native_{ds.lower()}_{frame}.json').read_text());comps,counts=build_components(target)
  st=np.asarray(e['seed_xyz'],float);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix();gp,gR,gtmeta=gt_pose(ds,frame,int(e['header_ns']))
  fits={}
  for name,opts in [('H2-B',dict(hard_support_guard=False,robust='huber',outlier_cost=2.)),
                    ('H2-C',dict(hard_support_guard=False,robust='geman_mcclure',gm_scale=2.,outlier_cost=2.)),
                    ('H2-D',dict(hard_support_guard=False,robust='geman_mcclure',gm_scale=2.,outlier_cost=2.))]:
   obj=H2Objective(native,comps,source,st,sR,**opts);t=time.perf_counter()
   fit=obj.solve(settings,max_outer=8,max_backtracks=9 if name=='H2-D' else 1);fit['elapsed_ms']=(time.perf_counter()-t)*1000
   pt,pR=pose(obj,fit);fit['pose_xyz']=pt.tolist();fit['pose_qxyzw']=Rotation.from_matrix(pR).as_quat().tolist();fit['gt_error']=errors(pt,pR,gp,gR)
   fit['classification']=classify(fit);fits[name]=fit
  events.append({'dataset':ds,'frame':frame,'event_id':e['event_id'],'header_ns':int(e['header_ns']),
   'source_sha256':e['source_sha256'],'map_sha256':e['map_sha256'],'native_export_sha256':sha(ARCH/f'native/native_{ds.lower()}_{frame}.json'),
   'source_n':len(source),'map_n':len(target),'components':len(comps),'component_stats':counts,
   'gt_contract':gtmeta,'historical_H2_A':e['H2'],'fits':fits})
  # Include all requested historical methods using only archived structured rows.
  methods=[('N0',e['native_ndt']),('N1',e['historical_N1']),('N2',e['fits']['N2']),
           ('H1-L',e['historical_H1_LBFGSB']),('H1-T',e['fits']['H1-T']),
           ('H2-A',e['H2']),*fits.items()]
  for name,f in methods:
   er=f.get('gt_error',{})
   rows.append({'dataset':ds,'frame':frame,'method':name,'status':f.get('status',f.get('message')),
    'converged':bool(f.get('converged',f.get('success',False))),'iterations':f.get('iterations',f.get('outer_iterations')),
    'gradient_norm':f.get('projected_gradient_inf',f.get('gradient_norm_scaled')),
    'lateral_m':er.get('lateral_m'),'longitudinal_m':er.get('longitudinal_m'),'xy_m':er.get('xy_m'),
    'yaw_deg':er.get('yaw_deg'),'elapsed_ms':f.get('elapsed_ms')})
  print(ds,frame,*(f'{k}:{v["status"]}' for k,v in fits.items()),flush=True)
 OUT.mkdir(parents=True,exist_ok=True)
 doc={'classification':'IN_PROGRESS','parameters':{'eta':.1,'sigma_g_m':.05,'huber_delta':2.,'gm_scale':2.,'gm_cap_and_outlier_cost':2.,'outer_refreshes':8,'backtracks_D':9},
  'settings':settings.__dict__,'source_candidate_sha256':sha(ROOT/'research/adaptive_ndt_20261210/fa4/optimization/h2_candidate.py'),
  'fa3_input_sha256':sha(BASE/'results/candidate_alignments.json'),'events':events}
 (OUT/'h2_ablation.json').write_text(json.dumps(json_safe(doc),indent=2,allow_nan=False)+'\n')
 with (OUT/'candidate_comparison.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print('wrote',OUT/'h2_ablation.json')

def classify(f):
 s=f['status']
 if f.get('converged') and s in ('outer_step_tolerance','gradient_tolerance'):return 'VALID_ENGINEERING_CONVERGENCE'
 if 'bound' in s or 'stall' in s:return 'BOUND_OR_STEP_STALL'
 if 'limit' in s:return 'ITERATION_LIMIT'
 if 'decrease' in s:return 'OUTER_ACCEPTANCE_FAILURE'
 return 'NOT_CONVERGED:'+s

if __name__=='__main__':main()
