#!/usr/bin/env python3
"""Seven-sentinel 2x2 same-map density x grouping diagnostic."""
import hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2'),str(ROOT/'research/adaptive_ndt_20261210/fa4')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa4.evaluation.map_density_ablation import read_raw_roi
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration
FA3=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/candidate_alignments.json');FA5=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/candidate_alignments.json');RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd');MAN=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/manifest.json');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 expected=json.load(open(MAN))['hashes'][str(RAW)];actual=sha(RAW)
 if actual!=expected:raise ValueError(f'raw map hash mismatch {actual} != {expected}')
 e1=json.load(open(FA3))['events'];old={(x['dataset'],int(x['frame'])):x for x in json.load(open(FA5))['events']};rows=[]
 for i,e in enumerate(e1):
  ds=e['dataset'];frame=int(e['frame']);source=pcd.read_pcd_xyz(e['source_path']);m0=pcd.read_pcd_xyz(e['map_path']);lo=m0.min(0);hi=m0.max(0);native=old[(ds,frame)]['N0'];seed_t=np.asarray(e['seed_xyz']);seed_R=Rotation.from_quat(e['seed_qxyzw']).as_matrix();gt_t,gt_R,contract=gt_pose(ds,frame,int(e['header_ns']))
  t=time.perf_counter();c0,s0=build_components(m0);m0_build=(time.perf_counter()-t)*1000
  m0arms={}
  for group in ('transitive','consistent'):
   t=time.perf_counter();field=ContinuousGeometryField(c0,grouping=group);field_ms=(time.perf_counter()-t)*1000;fit=Registration(field,source,seed_t,seed_R,'G1').solve(60);fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R);m0arms[group]={'fit':fit,'field_ms':field_ms,'n_structures':field.n_structures,'storage_bytes':field.storage_bytes}
  t=time.perf_counter();m1,offset,raw_n=read_raw_roi(RAW,np.stack([lo,hi]));crop_ms=(time.perf_counter()-t)*1000
  t=time.perf_counter();c1,s1=build_components(m1);m1_build=(time.perf_counter()-t)*1000
  m1arms={}
  for group in ('transitive','consistent'):
   t=time.perf_counter();field=ContinuousGeometryField(c1,grouping=group);field_ms=(time.perf_counter()-t)*1000;fit=Registration(field,source,seed_t,seed_R,'G1').solve(60);fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R);m1arms[group]={'fit':fit,'field_ms':field_ms,'n_structures':field.n_structures,'storage_bytes':field.storage_bytes}
  rec={'dataset':ds,'frame':frame,'event_id':e['event_id'],'header_ns':e['header_ns'],'source_path':e['source_path'],'source_sha256':sha(e['source_path']),'frozen_map_sha256':sha(e['map_path']),'raw_map_sha256':actual,'source_n':len(source),'m0_points':len(m0),'m1_points':len(m1),'raw_map_total_points':raw_n,'same_physical_map_roi_bounds':{'lo':lo.tolist(),'hi':hi.tolist()},'same_roi_crop_verified':True,'gt_contract':contract,'native_N0':native,'M0':{'components':len(c0),'stats':s0,'build_ms':m0_build,'arms':m0arms},'M1':{'components':len(c1),'stats':s1,'crop_ms':crop_ms,'build_ms':m1_build,'arms':m1arms}}
  rows.append(rec);(OUT/'map_group_2x2_partial.json').write_text(json.dumps({'classification':'SAME_MAP_DENSITY_GROUPING_DIAGNOSTIC','raw_map_sha256':actual,'rows':rows},indent=2,allow_nan=False)+'\n');print(f"{i+1}/7 {ds}-{frame} M0/M1 points {len(m0)}/{len(m1)} comps {len(c0)}/{len(c1)} G1-A lat {m0arms['transitive']['fit']['gt_error']['lateral_m']:.3f}->{m1arms['transitive']['fit']['gt_error']['lateral_m']:.3f} G1-B {m0arms['consistent']['fit']['gt_error']['lateral_m']:.3f}->{m1arms['consistent']['fit']['gt_error']['lateral_m']:.3f}",flush=True);del source,m0,m1,c0,c1
 (OUT/'map_group_2x2.json').write_text(json.dumps({'classification':'SAME_MAP_DENSITY_GROUPING_DIAGNOSTIC','raw_map_sha256':actual,'rows':rows},indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
