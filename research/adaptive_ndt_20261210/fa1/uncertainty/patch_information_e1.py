#!/usr/bin/env python3
"""Spatial-block directional information proxy for fixed E1 patch-field poses.

This is conditional geometry observability, not covariance or a correctness score.
"""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve();FA1=HERE.parents[1]
sys.path.insert(0,str(FA1))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField
CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
CAND=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results/e1_gaussian_patch_sentinel.json')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results')
EVENTS=(16,26,46,65);BLOCK_M=5.
def read(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(r,prefix):
 p=np.array([float(r[prefix+k]) for k in 'xyz']);q=Rotation.from_quat([float(r[prefix+'q'+k]) for k in 'xyzw']);return p,q.as_matrix()
def analyze(src,p,R,field):
 y=src@R.T+p;_,gE,D=field.query_energy_gradient(y)
 # For unsigned distance, the sign of a residual Jacobian is arbitrary; its
 # outer product is invariant. Exact-zero points use no direction and are omitted.
 gd=np.divide(gE,D[:,None],out=np.zeros_like(gE),where=D[:,None]>1e-8)
 valid=D>1e-8;radius=max(float(np.sqrt(np.mean(np.sum((src-src.mean(0))**2,axis=1)))),1e-6)
 rot=src@R.T;Jrot=-np.array([[[0.,-z,y0],[z,0.,-x],[-y0,x,0.]] for x,y0,z in rot])
 Jr=np.einsum('ni,nij->nj',gd,Jrot)/radius
 J=np.concatenate([gd,Jr],axis=1)
 block=np.floor(y/BLOCK_M).astype(np.int64);keys=[tuple(x) for x in block]
 groups={}
 for i,k in enumerate(keys):groups.setdefault(k,[]).append(i)
 mats={k:(J[ix].T@J[ix])/len(src) for k,ix in groups.items() if np.any(valid[ix])}
 H=sum(mats.values(),np.zeros((6,6)));ev,U=np.linalg.eigh(H);weak=U[:,0]
 trace={k:float(np.trace(v)) for k,v in mats.items()};total=sum(trace.values())
 eff=(total*total/sum(v*v for v in trace.values())) if trace else 0.
 delete=[]
 for k,v in mats.items():
  Ho=H-v;ee,V=np.linalg.eigh(Ho);ww=V[:,0];angle=float(np.degrees(np.arccos(np.clip(abs(weak@ww),-1.,1.))))
  delete.append({'block_xyz':[int(q) for q in k],'source_points':len(groups[k]),'trace_information':trace[k],'weakest_eigenvalue':float(ee[0]),'weak_direction_rotation_deg':angle})
 return {'source_points':len(src),'valid_nonzero_distance_points':int(valid.sum()),'zero_distance_fraction':float(1-valid.mean()),'source_rms_radius_m':radius,'scaled_parameterization':'translation m; rotation coordinate radius_m*rad','block_size_world_m':BLOCK_M,'spatial_blocks':len(mats),'effective_information_blocks':float(eff),'H_normalized_per_source':H.tolist(),'eigenvalues_weak_to_strong':ev.tolist(),'weak_direction_translation_part':weak[:3].tolist(),'weak_direction_rotation_scaled_part':weak[3:].tolist(),'delete_one_block':delete,'interpretation':'conditional local geometry information only; no residual noise scale/correlation calibration; not Sigma_pose'}
def main():
 cap={int(r['event_id']):r for r in read(CAP)};cand=json.load(CAND.open());cand_by={int(r['event_id']):r for r in cand['results']};rows=[]
 for ev in EVENTS:
  r=cap[ev];c=cand_by[ev];src=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8)
  seedp,seedR=pose(r,'seed_');matchp,matchR=pose(r,'match_')
  candidate=c['alignments']['quadratic']['solution'];cp=np.array(candidate['pose_xyz']);cR=Rotation.from_quat(candidate['pose_qxyzw']).as_matrix()
  methods={'ndt_match':(matchp,matchR),'patch_quadratic_terminal':(cp,cR)};mout={}
  for name,(p,R) in methods.items():
   t=time.perf_counter();mout[name]=analyze(src,p,R,field);mout[name]['analysis_ms']=(time.perf_counter()-t)*1000
  rows.append({'event_id':ev,'frame':int(r['physical_frame_id']),'ndt_match_error':c['gt_error_ndt_match'],'candidate_error':candidate and c['alignments']['quadratic']['gt_error'],'methods':mout})
  print(ev,r['physical_frame_id'],[(k,v['spatial_blocks'],round(v['effective_information_blocks'],2),[round(x,5) for x in v['eigenvalues_weak_to_strong'][:2]]) for k,v in mout.items()],flush=True)
 result={'study':'E1 fixed-pose local geometry-information proxy with 5m world spatial blocks','events':list(EVENTS),'source_sha256':sha(HERE),'field_sha256':sha(FA1/'geometry/gaussian_patch_field.py'),'capture_sha256':sha(CAP),'candidate_result_sha256':sha(CAND),'block_size_m':BLOCK_M,'results':rows,'qualification':'local conditional curvature and delete-one-block sensitivity only; not calibrated noise or estimator covariance; absolute branch remains separately assessed with GT after analysis'}
 (OUT/'patch_spatial_information_e1.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':main()
