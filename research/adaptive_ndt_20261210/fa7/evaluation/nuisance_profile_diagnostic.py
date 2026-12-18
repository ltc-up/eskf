#!/usr/bin/env python3
"""Expand lateral-yaw profile with small nuisance-DOF relaxation on each scene."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa7.evaluation.same_pose_objective_analysis import NDTField,UDFField,g1_eval,profile_with_nuisance
BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15';E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt'
CAP=E1/'capture/capture_index_precise.csv';GT=E1.parent/'analysis/gt_pairs.csv';PRIOR=ARCH/'prior_reconstruction.json';UDFJ=BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json';FA6=BASE/'eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/e1_diagnostic.json';NMAN=ARCH/'native_exports/manifest.json'
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def sha(p):import hashlib;return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(p,q):return np.asarray(p,float),Rotation.from_quat(np.asarray(q,float))
def main():
 cap={int(x['physical_frame_id']):x for x in rows(CAP)};gt={int(x['header_ns']):x for x in rows(GT)};prior={int(x['header_ns']):x for x in json.load(open(PRIOR))['rows']};udfj=json.load(open(UDFJ));meta={x['map_sha256']:x for x in udfj['fields']};fa={int(x['frame']):x for x in json.load(open(FA6))['events']};nm=json.load(open(NMAN));native={x['map_sha256']:json.load(open(x['export_path'])) for x in nm['maps']}
 frames=[]
 for fr in (474,843,1170,1911):
  c=cap[fr];g=gt[int(c['header_ns'])];src=pcd.read_pcd_xyz(c['source_file']);target=pcd.read_pcd_xyz(c['map_file']);msha=sha(c['map_file']);nfield=NDTField(native[msha],src);components,_=build_components(target);gfield=ContinuousGeometryField(components,grouping='consistent');uf=UDFField(meta[msha]);pr=prior[int(c['header_ns'])];nm_pose=pose(pr['match_mcap_xyz'],pr['match_mcap_qxyzw']);gR=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);heading=gR.apply([1.,0,0]);heading[2]=0;heading/=np.linalg.norm(heading);lat=np.array([-heading[1],heading[0],0]);lon=heading
  evals={'NDT':lambda pp:nfield.evaluate(pp,src),'UDF':lambda pp:uf.evaluate(pp,src),'G1B':lambda pp:g1_eval(gfield,pp,src)}
  for method,fn in evals.items():
   vals,trace=profile_with_nuisance(fn,nm_pose,lat,lon,(-.30,.30),(-np.deg2rad(.4),np.deg2rad(.4)))
   frames.append({'frame':fr,'window':int(g['window']),'physical_scene':{474:'bend_A',843:'straight',1170:'bend_B',1911:'bend_B_repeat'}[fr],'method':method,'reference':'NDT match','slice':'lateral and yaw fixed; nuisance longitudinal/z/roll/pitch adjusted by at most 2 accepted bounded descent steps per profile cell','lateral_grid_m':np.linspace(-.3,.3,5).tolist(),'yaw_grid_deg':np.degrees(np.linspace(-np.deg2rad(.4),np.deg2rad(.4),5)).tolist(),'objective_grid':vals.tolist(),'trace':trace})
  print('profile',fr,'done',flush=True)
 out=ARCH/'objective_profiles/nuisance_lateral_yaw_profiles.json';out.write_text(json.dumps({'method':'two-step bounded nuisance descent; coarse diagnostic profile, not a fully converged profile likelihood','frames':frames},indent=2,allow_nan=False)+'\n');print('wrote',len(frames))
if __name__=='__main__':main()
