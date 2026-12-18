#!/usr/bin/env python3
"""Preselected E1 four-frame qualification for the Gaussian-patch field."""
import csv,hashlib,json,time,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve();ROOT=HERE.parents[4]
sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField
from optimization.patch_registration import align
CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results')
EVENTS=(16,26,46,65)
def rows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(r,prefix):
 p=np.array([float(r[prefix+k]) for k in 'xyz']);q=[float(r[prefix+'q'+k]) for k in 'xyzw'];return p,Rotation.from_quat(q).as_matrix()
def err(p,R,g):
 gp=np.array([float(g['gt_'+k]) for k in 'xyz']);gR=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw'])
 d=(p-gp)[:2];head=gR.apply([1,0,0])[:2];head/=np.linalg.norm(head);lat=np.array([-head[1],head[0]])
 dyaw=(gR.inv()*Rotation.from_matrix(R)).as_euler('xyz')[2]
 return {'lateral_m':float(d@lat),'longitudinal_m':float(d@head),'xy_m':float(np.linalg.norm(d)),'yaw_deg':float(np.degrees(dyaw))}
def main():
 cap=rows(CAP);gt={int(r['frame']):r for r in rows(GT)};selected={int(r['event_id']):r for r in cap};out=[]
 for event in EVENTS:
  r=selected[event];frame=int(r['physical_frame_id']);source=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);sp,sR=pose(r,'seed_');mp,mR=pose(r,'match_')
  t=time.perf_counter();field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8);build=(time.perf_counter()-t)*1000
  alignments={}
  for method,delta in [('quadratic',None),('huber1m',1.0)]:
   t=time.perf_counter();opt=align(source,sp,sR,field,huber_scale=delta);opt['align_wall_ms']=(time.perf_counter()-t)*1000
   cp=np.array(opt['pose_xyz']);cR=Rotation.from_quat(opt['pose_qxyzw']).as_matrix()
   cpts=source@cR.T+cp;_,_,cd=field.query_energy_gradient(cpts)
   alignments[method]={'solution':opt,'gt_error':err(cp,cR,gt[frame]),'support_fraction_distance_lt_1m':float(np.mean(cd<1)), 'mean_patch_distance_m':float(cd.mean())}
  g=gt[frame]
  # Fixed-pose and terminal support/error after optimizer; GT consumed only here.
  _,_,sd=field.query_energy_gradient(source@sR.T+sp);_,_,md=field.query_energy_gradient(source@mR.T+mp)
  out.append({'event_id':event,'frame':frame,'window':int(g['window']),'header_ns':r['header_ns'],'source_path':r['source_file'],'map_path':r['map_file'],'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'source_n':len(source),'target_n':len(target),'field':{'voxel_m':1.5,'min_points':4,'max_planarity_ratio':.15,'min_linearity_ratio':.05,'normal_knn':16,'normal_cosine':.8,'patch_radius_m':field.patches.radius,'patch_count':field.patches.cells,'rejected_voxel_count':field.patches.rejected,'build_ms':build},'seed_pose':{'xyz':sp.tolist(),'qxyzw':Rotation.from_matrix(sR).as_quat().tolist()},'ndt_match_pose':{'xyz':mp.tolist(),'qxyzw':Rotation.from_matrix(mR).as_quat().tolist()},'alignments':alignments,'support_fraction_distance_lt_1m':{'seed':float(np.mean(sd<1)),'ndt_match':float(np.mean(md<1))},'mean_patch_distance_m':{'seed':float(sd.mean()),'ndt_match':float(md.mean())},'gt_error_ndt_match':err(mp,mR,g)})
  print(event,frame,'patches',field.patches.cells,'build_ms',round(build),[(k,v['solution']['status'],round((abs(err(mp,mR,g)['lateral_m'])-abs(v['gt_error']['lateral_m']))*100,2)) for k,v in alignments.items()],flush=True)
 result={'study':'E1 preselected middle event in windows 1,2,4,6; frozen Source/ROI/Seed; GT is posthoc only','events':list(EVENTS),'selection':'same preregistered grid-phase sentinels, selected by window/event id before candidate results','source_sha256':sha(HERE),'patch_field_sha256':sha(HERE.parent/'gaussian_patch_field.py'),'optimizer_sha256':sha(HERE.parents[1]/'optimization/patch_registration.py'),'capture_sha256':sha(CAP),'gt_sha256':sha(GT),'results':out}
 OUT.mkdir(parents=True,exist_ok=True);(OUT/'e1_gaussian_patch_sentinel.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':main()
