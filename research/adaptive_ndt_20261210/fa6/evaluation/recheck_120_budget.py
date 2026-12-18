#!/usr/bin/env python3
"""Separate 120-step diagnostics for the FA5 capped E1-1911 and T8-1011."""
import json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration
A=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/candidate_alignments.json');N=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native');OLD=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/candidate_alignments.json');O=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 archived=json.load(open(A))['events'];old={(e['dataset'],int(e['frame'])):e for e in json.load(open(OLD))['events']};rows=[]
 for ds,frame,arm in [('E1',1911,'G1'),('T8',1011,'G2')]:
  e=next(e for e in archived if e['dataset']==ds and int(e['frame'])==frame);npth=N/f'native_{ds.lower()}_{frame}.json';native=json.load(open(npth));src=pcd.read_pcd_xyz(e['source_path']);tgt=pcd.read_pcd_xyz(e['map_path']);comp,_=build_components(tgt);field=ContinuousGeometryField(comp,native);st=np.array(e['seed_xyz']);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix();fit=Registration(field,src,st,sR,arm).solve(120);base=old[(ds,frame)]['fits'][arm];delta=np.asarray(fit['pose_xyz'])-np.asarray(base['pose_xyz']);R120=Rotation.from_quat(fit['pose_qxyzw']);R60=Rotation.from_quat(base['pose_qxyzw']);ang=float(np.degrees((R60.inv()*R120).magnitude()));rows.append({'dataset':ds,'frame':frame,'arm':arm,'historical_60_status':base['status'],'historical_60_iterations':base['iterations'],'historical_60_pose':base['pose_xyz'],'diagnostic_120_status':fit['status'],'diagnostic_120_converged':fit['converged'],'diagnostic_120_iterations':fit['iterations'],'translation_change_xyz_mm':(delta*1000).tolist(),'translation_change_norm_mm':float(np.linalg.norm(delta)*1000),'rotation_change_deg':ang,'pose_120':fit['pose_xyz'],'gradient_inf':fit['projected_gradient_inf'],'source_sha256':sha(e['source_path']),'map_sha256':sha(e['map_path']),'native_sha256':sha(npth)});print(ds,frame,arm,rows[-1]['historical_60_status'],'->',fit['status'],fit['iterations'],'delta mm',rows[-1]['translation_change_norm_mm'],flush=True)
 (O/'budget_60_vs_120.json').write_text(json.dumps({'classification':'DIAGNOSTIC_BUDGET_ONLY','rows':rows},indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
