#!/usr/bin/env python3
"""Exploratory semantic repair: point fallback fades in only as surface support fades."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration

BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/candidate_alignments.json')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results')
def main():
    rows=[]
    # Reproduce the historical FA5 arm; the corrected G3S is not a FA5 result.
    for e in json.loads(BASE.read_text())['events']:
        ds,frame=e['dataset'],int(e['frame'])
        source=pcd.read_pcd_xyz(e['source_path']);target=pcd.read_pcd_xyz(e['map_path'])
        native=json.loads((ARCH/f'native_{ds.lower()}_{frame}.json').read_text())
        components,_=build_components(target)
        field=ContinuousGeometryField(components,native,target,add_lines=True)
        reg=Registration(field,source,np.asarray(e['seed_xyz']),Rotation.from_quat(e['seed_qxyzw']).as_matrix(),'G3S_LEGACY')
        fit=reg.solve()
        gt_t,gt_R,_=gt_pose(ds,frame,int(e['header_ns']))
        fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R)
        rows.append({'dataset':ds,'frame':frame,'fit':fit})
        print(ds,frame,fit['status'],'lat_cm',round(abs(fit['gt_error']['lateral_m'])*100,2),
              'plane',fit['plane_used'],'point',fit['point_used'],flush=True)
    (OUT/'sparse_repair_exploratory.json').write_text(json.dumps({'classification':'POST_HOC_SEMANTIC_REPAIR_NOT_INDEPENDENT_GATE','rows':rows},indent=2,allow_nan=False)+'\n')
    with (OUT/'sparse_repair_exploratory.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['dataset','frame','status','converged','lateral_m','xy_m','yaw_deg','plane_used','line_used','point_used','elapsed_ms'])
        w.writeheader()
        for r in rows:
            v=r['fit'];w.writerow({'dataset':r['dataset'],'frame':r['frame'],'status':v['status'],'converged':v['converged'],
              'lateral_m':v['gt_error']['lateral_m'],'xy_m':v['gt_error']['xy_m'],'yaw_deg':v['gt_error']['yaw_deg'],
              'plane_used':v['plane_used'],'line_used':v['line_used'],'point_used':v['point_used'],'elapsed_ms':v['elapsed_ms']})
if __name__=='__main__':main()
