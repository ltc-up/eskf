#!/usr/bin/env python3
"""One-shot optimizer cross on preselected frames and a single frozen objective."""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve();FA1=HERE.parents[1]
sys.path.insert(0,str(FA1))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField
from optimization.patch_registration import align,align_scaled,align_gn_lm
CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results')
EVENTS=(16,26,46,65)
def read(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(r,prefix):
 p=np.array([float(r[prefix+k]) for k in 'xyz']);q=[float(r[prefix+'q'+k]) for k in 'xyzw'];return p,Rotation.from_quat(q).as_matrix()
def eval_pose(p,qxy,g):
 pg=np.array([float(g['gt_'+k]) for k in 'xyz']);qg=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);q=Rotation.from_quat(qxy)
 d=(p-pg)[:2];head=qg.apply([1,0,0])[:2];head/=np.linalg.norm(head);lat=np.array([-head[1],head[0]])
 return {'lateral_m':float(d@lat),'longitudinal_m':float(d@head),'xy_m':float(np.linalg.norm(d)),'yaw_deg':float(np.degrees((qg.inv()*q).as_euler('xyz')[2]))}
def main():
 caps={int(r['event_id']):r for r in read(CAP)};gt={int(r['frame']):r for r in read(GT)};res=[]
 for ev in EVENTS:
  r=caps[ev];frame=int(r['physical_frame_id']);src=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);sp,sR=pose(r,'seed_')
  field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8)
  methods={'O0_lbfgsb':align,'O1_scaled_lbfgsb':align_scaled,'O2_damped_gn_lm':align_gn_lm};solutions={}
  for name,fn in methods.items():
   t=time.perf_counter();sol=fn(src,sp,sR,field);sol['wall_ms']=(time.perf_counter()-t)*1000
   solutions[name]={'solution':sol,'gt_error':eval_pose(np.asarray(sol['pose_xyz']),sol['pose_qxyzw'],gt[frame])}
  res.append({'event_id':ev,'frame':frame,'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'source_n':len(src),'target_n':len(target),'patch_count':field.patches.cells,'seed_xyz':sp.tolist(),'methods':solutions})
  print(ev,frame,[(k,v['solution']['status'],v['solution']['iterations'],round(v['solution']['cost_m2'],4),round(v['gt_error']['lateral_m'],3)) for k,v in solutions.items()],flush=True)
 out={'study':'same bounded Gaussian patch objective, same E1 source/map/seed, three predeclared optimizers; GT used after optimization','events':list(EVENTS),'objective':'mean 0.5 * nearest bounded patch distance squared','settings':{'voxel_m':1.5,'min_points':4,'max_iterations':60,'translation_bounds_m':1.5,'rotation_bounds_rad':.08,'robust_kernel':'none'},'source_sha256':sha(HERE),'optimizer_sha256':sha(FA1/'optimization/patch_registration.py'),'capture_sha256':sha(CAP),'gt_sha256':sha(GT),'results':res}
 OUT.mkdir(parents=True,exist_ok=True);(OUT/'optimizer_cross_e1.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':main()
