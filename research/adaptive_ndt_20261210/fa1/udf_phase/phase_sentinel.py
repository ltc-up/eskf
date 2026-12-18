#!/usr/bin/env python3
"""Five-phase fixed-input UDF sensitivity screen on preregistered E1 sentinels."""
import csv, hashlib, json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve()
sys.path.insert(0,str(HERE.parents[1]))
from historical_audit import udf_field_impl_snapshot as impl
from udf_phase.registration import optimize
CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results')
H=.5; DMAX=4.; MARGIN=np.array([14.,14.,5.])
PHASES={'U0':(0.,0.,0.),'U1':(.25,0.,0.),'U2':(0.,.25,0.),'U3':(.25,.25,0.),'U4':(.25,.25,.25)}
WINDOWS=(1,2,4,6)
def rows(path):
 with path.open(newline='') as f:return list(csv.DictReader(f))
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def win(e):
 e=int(e);return (e-1)//10 if e<=50 else (5 if e<=59 else 6)
def pose(row,prefix):
 p=np.array([float(row[prefix+k]) for k in 'xyz'])
 q=Rotation.from_quat([float(row[prefix+'q'+k]) for k in 'xyzw'])
 return p,q.as_matrix()
def fit_field(target,world,phase):
 phase=np.asarray(phase); lo=np.floor((world.min(0)-MARGIN)/H)*H+phase
 hi=np.ceil((world.max(0)+MARGIN)/H)*H+phase
 t=time.perf_counter();f=impl.UDF(target,lo,hi,H)
 return f,(time.perf_counter()-t)*1000
def score(field,src,p,R):
 x=src@R.T+p;d,g=field.query(x)
 return {'mean_distance_m':float(np.mean(d)),'mean_half_squared_m2':float(np.mean(.5*d*d)),
         'gradient_translation':np.mean(d[:,None]*g,axis=0).tolist(),
         'support_d_lt_1m':float(np.mean(d<1.)),'support_d_lt_4m':float(np.mean(d<4.))}
def main():
 OUT.mkdir(parents=True,exist_ok=True); cap=rows(CAP); gt={r['header_ns']:r for r in rows(GT)}
 # Select the middle event id in each pre-registered window, independent of GT/candidate outcome.
 chosen=[]
 for w in WINDOWS:
  group=[r for r in cap if win(r['event_id'])==w]
  group=sorted(group,key=lambda r:int(r['event_id']))
  chosen.append(group[len(group)//2])
 results=[]
 for row in chosen:
  src=impl.read_pcd_xyz(row['source_file']); target=impl.read_pcd_xyz(row['map_file'])
  seedp,seedR=pose(row,'seed_'); matchp,matchR=pose(row,'match_')
  world=src@seedR.T+seedp; phase_rows=[]; phase_poses=[]
  for name,phase in PHASES.items():
   field,build_ms=fit_field(target,world,phase)
   fixed={'seed':score(field,src,seedp,seedR),'ndt_match':score(field,src,matchp,matchR)}
   opt=optimize(src,field,seedp,seedR)
   phase_poses.append((name,np.array(opt['pose_xyz']),Rotation.from_quat(opt['pose_qxyzw'])))
   phase_rows.append({'phase':name,'phase_m':list(phase),'field_build_ms':build_ms,'shape':field.shape.tolist(),
      'target_n':len(target),'source_n':len(src),'fixed_pose':fixed,'align':opt})
  gtrow=gt[row['header_ns']]
  gtp=np.array([float(gtrow['gt_'+k]) for k in 'xyz'])
  gtq=Rotation.from_quat([float(gtrow['gt_q'+k]) for k in 'xyzw'])
  poses=[]
  for name,p,q in phase_poses:
   tang=gtq.apply([1,0,0])[:2];tang/=np.linalg.norm(tang);lat=np.array([-tang[1],tang[0]])
   err=p-gtp
   poses.append({'phase':name,'pose_xyz':p.tolist(),'lateral_error_m':float(err[:2]@lat),
      'xy_error_m':float(np.linalg.norm(err[:2])),'abs_yaw_error_deg':float(abs((q*gtq.inv()).as_euler('xyz',degrees=True)[2]))})
  xyz=np.array([x[1] for x in phase_poses]); yaws=np.array([x[2].as_euler('xyz')[2] for x in phase_poses])
  results.append({'window':win(row['event_id']),'event_id':int(row['event_id']),
      'physical_frame_id':row['physical_frame_id'],'header_ns':row['header_ns'],
      'source_sha256':sha(row['source_file']),'map_sha256':sha(row['map_file']),
      'source_file':row['source_file'],'map_file':row['map_file'],
      'seed_xyz':seedp.tolist(),'ndt_match_xyz':matchp.tolist(),
      'phases':phase_rows,'pose_gt_errors':poses,
      'max_phase_terminal_xy_spread_m':float(np.max(np.linalg.norm(xyz[:,None,:2]-xyz[None,:,:2],axis=2))),
      'max_phase_terminal_lateral_spread_m':float(max(x['lateral_error_m'] for x in poses)-min(x['lateral_error_m'] for x in poses)),
      'max_phase_terminal_yaw_spread_deg':float(np.rad2deg(np.max(yaws)-np.min(yaws)))})
 out={'study':'fixed frozen physical inputs; only grid origin phase changes; GT loaded after all alignments',
      'preselected_windows':list(WINDOWS),'selection':'middle event_id in each window, independent of GT and candidate result',
      "spacing_m":H,"truncation_m":DMAX,"phase_definitions_m":PHASES,
      "udf_source_sha256":sha(HERE.parents[1]/"historical_audit/udf_field_impl_snapshot.py"),
      "optimizer_source_sha256":sha(HERE.parent/"registration.py"),"results":results}
 (OUT/'grid_phase_sentinel_results.json').write_text(json.dumps(out,indent=2))
 print(json.dumps(out,indent=2))
if __name__=='__main__':main()
