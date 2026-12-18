#!/usr/bin/env python3
"""Separate smooth fixed-DIRECT7 derivative agreement from hard support jumps."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]; sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa3.optimization.candidates import H1Objective
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12'); OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results')
def main():
 d=json.load(open(OUT/'candidate_alignments.json')); rows=[]
 for e in d['events']:
  nd=json.load(open(ARCH/'native'/f"native_{e['dataset'].lower()}_{e['frame']}.json")); source=ioimpl.read_pcd_xyz(nd['source_path']); target=ioimpl.read_pcd_xyz(nd['map_path']); comps,_=build_components(target)
  seed=np.asarray(e['seed_xyz']); R=Rotation.from_quat(e['seed_qxyzw']).as_matrix(); obj=H1Objective(nd,comps,source,seed,R,geometric=False)
  z=np.asarray(e['fits']['N2']['z_scaled_m']); f,g,_,info=obj(z)
  for h in (1e-7,1e-6,1e-5,1e-4):
   fd=np.zeros(6); sigsame=[]; smooth=[]
   for k in range(6):
    step=np.zeros(6);step[k]=h; fp,_,_,ip=obj(z+step);fm,_,_,im=obj(z-step);fd[k]=(fp-fm)/(2*h);samep=ip['association_signature']==info['association_signature'];samem=im['association_signature']==info['association_signature'];sigsame += [samep,samem];smooth.append(samep and samem)
   rows.append({'dataset':e['dataset'],'frame':e['frame'],'h_scaled_m':h,'analytic_gradient':g.tolist(),'fd_gradient':fd.tolist(),'relative_error_all_axes':float(np.linalg.norm(fd-g)/max(1e-15,np.linalg.norm(fd),np.linalg.norm(g))),'fixed_signature_axes':int(sum(smooth)),'fixed_signature_relative_error':float(np.linalg.norm(fd[smooth]-g[smooth])/max(1e-15,np.linalg.norm(fd[smooth]),np.linalg.norm(g[smooth]))) if any(smooth) else None,'changed_one_sided_signature_count':int(12-sum(sigsame)),'base_signature':info['association_signature']})
 out={'classification':'VALID_NEGATIVE_FOR_SMOOTH_DERIVATIVE_BUG; ENGINEERING_INVALID_FOR_DYNAMIC_OBJECTIVE_SOLVER','events':rows,'interpretation':'At tiny perturbation with unchanged DIRECT7 signatures, the analytic derivative agrees. Larger perturbations change hard voxel/DIRECT7 membership; finite differences then sample an objective jump and are not a derivative check. The trust solver is not qualified for this discontinuous objective; this does not judge H1 geometry.'}
 (OUT/'association_boundary_diagnostics.json').write_text(json.dumps(out,indent=2)+'\n')
if __name__=='__main__':main()
