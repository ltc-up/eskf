#!/usr/bin/env python3
"""Two preselected FA4 map-density sentinels with the *same* FA5 G1/G2 formulas."""
import json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa4.evaluation.map_density_ablation import read_raw_roi,sha
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration

BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/candidate_alignments.json')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native')
RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/map_expression_diagnostic.json')
KEEP={('E1',475),('T8',1011)}

def main():
    original=json.loads(BASE.read_text())['events']
    rows=[]
    for e in original:
        ds,frame=e['dataset'],int(e['frame'])
        if (ds,frame) not in KEEP:continue
        native=json.loads((ARCH/f'native_{ds.lower()}_{frame}.json').read_text())
        source=pcd.read_pcd_xyz(e['source_path']);m0=pcd.read_pcd_xyz(e['map_path'])
        lo,hi=m0.min(0),m0.max(0)
        m1,offset,raw_n=read_raw_roi(RAW,np.stack([lo,hi]))
        gt_t,gt_R,_=gt_pose(ds,frame,int(e['header_ns']))
        reps=[]
        for label,points in (('M0_frozen_roi',m0),('M1_same_raw_map',m1)):
            st=time.perf_counter();components,stats=build_components(points);build_ms=(time.perf_counter()-st)*1000
            field=ContinuousGeometryField(components,native)
            s_t=np.asarray(e['seed_xyz']);s_R=Rotation.from_quat(e['seed_qxyzw']).as_matrix()
            poses=[]
            for name,p in (('seed',native['seed_pose']),('N0',native['native_pose'])):
                x=source@Rotation.from_quat(p['qxyzw']).as_matrix().T+np.asarray(p['xyz'])
                for arm in ('G1','G2'):
                    q=field.query(x,arm)
                    poses.append({'pose':name,'arm':arm,'cost':float(np.mean(q.cost)),
                                  'supported':int(q.supported.sum()),'plane_used':int(q.plane_used.sum()),
                                  'pairs':q.pair_count,'query_ms':q.query_ms})
            aligns=[]
            for arm in ('G1','G2'):
                fit=Registration(field,source,s_t,s_R,arm).solve()
                fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R)
                aligns.append({'arm':arm,'fit':fit})
                print(ds,frame,label,arm,fit['status'],'lat_cm',round(100*abs(fit['gt_error']['lateral_m']),2),flush=True)
            reps.append({'representation':label,'map_points':int(len(points)),'components':len(components),
                         'component_stats':stats,'component_build_ms':build_ms,
                         'field_precompute_ms':field.precompute_ms,'field_storage_bytes':field.storage_bytes,
                         'native_parent_fraction':float(field.has_native.mean()) if len(field.has_native) else None,
                         'fixed_pose_queries':poses,'aligns':aligns})
        rows.append({'dataset':ds,'frame':frame,'raw_map_sha256':sha(RAW),'raw_map_total_points':raw_n,
                     'same_roi_bounds_xyz_m':[lo.tolist(),hi.tolist()],'representations':reps})
        OUT.write_text(json.dumps({'classification':'MAP_EXPRESSION_DIAGNOSTIC_AFTER_SEVEN_FRAME_GATE_FAILURE','rows':rows},indent=2,allow_nan=False)+'\n')
    print('wrote',OUT)
if __name__=='__main__':main()
