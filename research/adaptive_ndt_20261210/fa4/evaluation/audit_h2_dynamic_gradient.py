#!/usr/bin/env python3
"""Compare frozen-weight GN gradient with the declared dynamic H2 objective."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import H2Objective
BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/results/h2_dynamic_gradient.json')
def main():
 raw=json.loads((BASE/'results/candidate_alignments.json').read_text());rows=[]
 for e in raw['events']:
  ds,fr=e['dataset'],int(e['frame'])
  if (ds,fr) not in [('E1',475),('T8',1011)]:continue
  native=json.loads((ARCH/f'native/native_{ds.lower()}_{fr}.json').read_text())
  source=ioimpl.read_pcd_xyz(e['source_path']);target=ioimpl.read_pcd_xyz(e['map_path']);comps,_=build_components(target)
  sp=np.asarray(e['seed_xyz']);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix()
  obj=H2Objective(native,comps,source,sp,sR,hard_support_guard=False,robust='geman_mcclure',gm_scale=2.)
  z=np.zeros(6);frozen=obj.freeze(z);f,g,_,_=frozen(z);fd=np.zeros(6);eps=2e-6;stable=[]
  for k in range(6):
   d=np.zeros(6);d[k]=eps
   fp,ip=obj.full_cost(z+d);fm,im=obj.full_cost(z-d)
   fd[k]=(fp-fm)/(2*eps)
   stable.append(ip['association_signature']==im['association_signature']==frozen.info['association_signature'])
  denom=max(1e-15,np.linalg.norm(fd));cos=float(g@fd/(max(1e-15,np.linalg.norm(g)*denom)))
  rows.append({'dataset':ds,'frame':fr,'objective_cost':f,'gradient_frozen_weights':g.tolist(),
    'gradient_full_dynamic_fd':fd.tolist(),'gradient_norm_ratio_frozen_to_dynamic':float(np.linalg.norm(g)/denom),
    'relative_gradient_difference':float(np.linalg.norm(g-fd)/denom),'cosine':cos,
    'fd_axis_same_association':stable,'seed_support':frozen.info})
 OUT.write_text(json.dumps({'classification':'VALID_GRADIENT_DIAGNOSTIC','epsilon_scaled':2e-6,
  'method':'central difference of complete dynamic association/responsibility objective; compare at exact first-consumption Seed; no GT used','frames':rows},indent=2)+'\n')
 print(json.dumps([{k:r[k] for k in ('dataset','frame','relative_gradient_difference','cosine','gradient_norm_ratio_frozen_to_dynamic','fd_axis_same_association')} for r in rows],indent=2))
if __name__=='__main__':main()
