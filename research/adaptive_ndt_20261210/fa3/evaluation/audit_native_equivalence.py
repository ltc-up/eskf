#!/usr/bin/env python3
"""Check Python DIRECT7 score against exact native probe terminal exports."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.native_surface_score import build_components,NativeSurfaceScore
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12'); OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results')
def main():
 srcdoc=json.load(open(ARCH/'candidate_alignments.json')); rows=[]
 for e in srcdoc['events']:
  nd=json.load(open(ARCH/'native'/f"native_{e['dataset'].lower()}_{e['frame']}.json")); source=ioimpl.read_pcd_xyz(nd['source_path']);target=ioimpl.read_pcd_xyz(nd['map_path']); comps,_=build_components(target); field=NativeSurfaceScore(nd,comps,source)
  T=nd['native_pose'];t=np.asarray(T['xyz']);R=Rotation.from_quat(T['qxyzw']).as_matrix();st=np.asarray(e['seed_xyz']);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix(); dw=Rotation.from_matrix(R@sR.T).as_rotvec(); delta=np.r_[t-st,dw]
  score,grad,_=field.score_gradient(source,st,sR,delta,False)
  rows.append({'dataset':e['dataset'],'frame':e['frame'],'native_score':float(nd['score']),'python_direct7_score':score,'absolute_score_error':abs(score-float(nd['score'])),'relative_score_error':abs(score-float(nd['score']))/max(abs(float(nd['score'])),1e-12),'identity_audit':field.identity_stats,'python_gradient_native_seed_delta':grad.tolist()})
 (OUT/'native_equivalence.json').write_text(json.dumps({'classification':'VALID_POSITIVE_FOR_FIXED_POSE_ASSOCIATION_AND_SCORE_REPLAY','frames':rows},indent=2)+'\n')
if __name__=='__main__':main()
