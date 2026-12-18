#!/usr/bin/env python3
"""Check whether transitive groups join incompatible co-supported components."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField,RADIUS_M

ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
FA5=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/candidate_alignments.json')

def incompatible(a,b):
    ka=0 if 'normal' in a else 1;kb=0 if 'normal' in b else 1
    if ka!=kb:return True
    ca=np.asarray(a['mean'],float);cb=np.asarray(b['mean'],float);d=ca-cb
    if not ka:
        na=np.asarray(a['normal'],float);nb=np.asarray(b['normal'],float)
        return abs(na@nb)<.95 or max(abs(na@d),abs(nb@d))>=.01
    ua=np.asarray(a['line_axis'],float);ub=np.asarray(b['line_axis'],float)
    return abs(ua@ub)<.95 or max(np.linalg.norm(d-(d@ua)*ua),np.linalg.norm(d-(d@ub)*ub))>=.05

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
    base=json.load(open(FA5));out=[]
    for e in base['events']:
        target=pcd.read_pcd_xyz(e['map_path']);source=pcd.read_pcd_xyz(e['source_path']);comps,stats=build_components(target)
        old=ContinuousGeometryField(comps,grouping='transitive');new=ContinuousGeometryField(comps,grouping='consistent')
        fit=e['fits']['G1'];R=Rotation.from_quat(fit['pose_qxyzw']).as_matrix();t=np.asarray(fit['pose_xyz'])
        x=source@R.T+t;tree=cKDTree(old.centers);lists=tree.query_ball_point(x,RADIUS_M)
        affected={'G1A':set(),'G1B':set()};pairs={'G1A':set(),'G1B':set()}
        for pi,ids in enumerate(lists):
            ids=sorted(ids)
            for ix,i in enumerate(ids):
                for j in ids[ix+1:]:
                    if incompatible(comps[i],comps[j]):
                        if old.structure[i]==old.structure[j]:affected['G1A'].add(pi);pairs['G1A'].add((i,j))
                        if new.structure[i]==new.structure[j]:affected['G1B'].add(pi);pairs['G1B'].add((i,j))
        qa=old.query(x,'G1');qb=new.query(x,'G1');gd=qb.gradient-qa.gradient;cd=qb.cost-qa.cost
        states={'same_G1A_terminal_pose':{'query_points':len(x),
          'G1A_points_with_merged_incompatible_pair':len(affected['G1A']),
          'G1B_points_with_merged_incompatible_pair':len(affected['G1B']),
          'G1A_distinct_incompatible_pairs_co_supported':len(pairs['G1A']),
          'G1B_distinct_incompatible_pairs_co_supported':len(pairs['G1B']),
          'G1A_G1B_cost_abs_delta_max_m2':float(np.max(np.abs(cd))),
          'G1A_G1B_points_cost_delta_gt_1e6':int(np.count_nonzero(np.abs(cd)>1e-6)),
          'G1A_G1B_gradient_delta_norm_max':float(np.max(np.linalg.norm(gd,axis=1))),
          'G1A_G1B_gradient_delta_vector_sum':gd.sum(0).tolist(),
          'G1A_G1B_gradient_delta_norm_sum':float(np.linalg.norm(gd,axis=1).sum()),
          'components_reassigned':int(np.count_nonzero(old.structure!=new.structure))}}
        out.append({'dataset':e['dataset'],'frame':e['frame'],'event_id':e['event_id'],
          'source_sha256':sha(e['source_path']),'map_sha256':sha(e['map_path']),'components':len(comps),
          'structures_G1A':old.n_structures,'structures_G1B':new.n_structures,'fit_terminal_states':states})
        print(e['dataset'],e['frame'],'A/B points',len(affected['G1A']),len(affected['G1B']),'incompatible pairs',len(pairs['G1A']),len(pairs['G1B']),flush=True)
    (ARCH/'real_bridge_audit.json').write_text(json.dumps({'classification':'REAL_FRAME_STRUCTURAL_REPARTITION_DIAGNOSTIC','rows':out},indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
